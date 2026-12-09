"""Ewaluacja przejazdu: pozycja z /odom_gt vs linia GT z CSV."""

import csv
import math
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from rclpy.node import Node


########### WCZYTYWANIE GT #########
def load_gt_path(csv_path):
    # CSV ma X,Y w milimetrach — zamieniamy na metry.
    points = []
    with open(csv_path, newline='', encoding='utf-8-sig') as file:
        for row in csv.DictReader(file):
            x = float(row['X']) / 1000.0
            y = float(row['Y']) / 1000.0
            points.append((x, y))
    return points


def path_length(points):
    # Suma długości odcinków polyline.
    total = 0.0
    for i in range(len(points) - 1):
        x0, y0 = points[i]
        x1, y1 = points[i + 1]
        total += math.hypot(x1 - x0, y1 - y0)
    return total


########### GEOMETRIA: BŁĄD POPRZECZNY #########
def distance_point_to_segment(px, py, ax, ay, bx, by):
    # Odległość punktu P od odcinka AB oraz parametr t w [0, 1].
    abx = bx - ax
    aby = by - ay
    apx = px - ax
    apy = py - ay
    ab2 = abx * abx + aby * aby

    if ab2 < 1e-12:
        return math.hypot(apx, apy), 0.0

    t = (apx * abx + apy * aby) / ab2
    if t < 0.0:
        t = 0.0
    elif t > 1.0:
        t = 1.0

    cx = ax + t * abx
    cy = ay + t * aby
    return math.hypot(px - cx, py - cy), t


def lateral_error_and_progress(px, py, points, segment_lengths, prev_s=None):
    # Cross-Track Error (CTE) = min odległość do polilinii;
    # postęp s wybierany ciągle względem prev_s.
    # Na zamkniętej pętli start≈meta: s=0 i s=L to ten sam punkt — NIE używamy
    # zawinięcia (bo |0−L|_wrap=0), tylko abs(s−prev_s) na odcinku [0, L].
    candidates = []
    s_before = 0.0
    for i in range(len(points) - 1):
        ax, ay = points[i]
        bx, by = points[i + 1]
        dist, t = distance_point_to_segment(px, py, ax, ay, bx, by)
        candidates.append((dist, s_before + t * segment_lengths[i]))
        s_before += segment_lengths[i]

    if not candidates:
        return 0.0, 0.0

    best_dist = min(c[0] for c in candidates)
    # Kandydaci prawie tak samo blisko (5 cm) — rozstrzygamy ciągłością.
    near = [c for c in candidates if c[0] <= best_dist + 0.05]
    if prev_s is None:
        _, best_s = min(near, key=lambda c: (c[0], c[1]))
    else:
        # Mały skok w s bez modulo; przy remisie bliższy CTE, potem mniejszy s.
        _, best_s = min(
            near,
            key=lambda c: (abs(c[1] - prev_s), c[0], c[1]),
        )

    return best_dist, best_s


########### METRYKI #########
def rmse(values):
    if not values:
        return 0.0
    acc = 0.0
    for v in values:
        acc += v * v
    return math.sqrt(acc / len(values))


def mean(values):
    if not values:
        return 0.0
    return sum(values) / len(values)


class EvaluateRun(Node):
    def __init__(self):
        super().__init__('evaluate_run')

        ########### PARAMETRY #########
        self.declare_parameter('controller_name', 'unknown')
        self.declare_parameter('path_source', 'gt')
        self.declare_parameter('track', 'linefollower_track')
        self.declare_parameter('odom_topic', '/odom_gt')
        self.declare_parameter('report_period', 10.0)  # sekundy między raportami
        self.declare_parameter('lap_finish_radius', 1.5)  # [m] powrót do startu
        self.declare_parameter('min_progress_ratio', 0.90)  # min. 90% długości toru
        self.declare_parameter('start_move_distance', 1.0)  # [m] od startu = „wystartował”
        self.declare_parameter('run_name', '')
        self.declare_parameter('results_dir', '')
        self.declare_parameter('exit_on_finish', False)
        self.declare_parameter('max_sim_time', 0.0)
        self.declare_parameter('stall_timeout', 0.0)
        self.declare_parameter('stall_min_progress', 0.25)
        self.declare_parameter('start_timeout', 0.0)

        self.controller_name = str(self.get_parameter('controller_name').value)
        self.path_source = str(self.get_parameter('path_source').value)
        self.track = str(self.get_parameter('track').value)
        report_period = float(self.get_parameter('report_period').value)
        self.lap_finish_radius = float(self.get_parameter('lap_finish_radius').value)
        self.min_progress_ratio = float(self.get_parameter('min_progress_ratio').value)
        self.start_move_distance = float(self.get_parameter('start_move_distance').value)
        self.run_name = str(self.get_parameter('run_name').value) or self.controller_name
        self.results_dir = str(self.get_parameter('results_dir').value)
        self.exit_on_finish = bool(self.get_parameter('exit_on_finish').value)
        self.max_sim_time = float(self.get_parameter('max_sim_time').value)
        self.stall_timeout = float(self.get_parameter('stall_timeout').value)
        self.stall_min_progress = float(self.get_parameter('stall_min_progress').value)
        self.start_timeout = float(self.get_parameter('start_timeout').value)
        self.results_saved = False

        ########### ŚCIEŻKA GT (CSV wybranego toru) #########
        csv_path = (
            Path(get_package_share_directory('roboracer_sim'))
            / 'worlds'
            / self.track
            / 'line_gt.csv'
        )
        if not csv_path.is_file():
            raise RuntimeError(f'Brak GT dla toru "{self.track}": {csv_path}')

        self.path = load_gt_path(csv_path)
        if len(self.path) < 2:
            raise RuntimeError(f'Za mało punktów w {csv_path}')

        # Długości kolejnych odcinków (raz na start).
        self.segment_lengths = []
        for i in range(len(self.path) - 1):
            x0, y0 = self.path[i]
            x1, y1 = self.path[i + 1]
            self.segment_lengths.append(math.hypot(x1 - x0, y1 - y0))

        self.total_path_length = path_length(self.path)
        self.start_x, self.start_y = self.path[0]

                ########### BUFER POMIARÓW #########
        self.lateral_errors = []       # Cross-Track Error [m] (błąd poprzeczny)
        self.along_track_errors = []   # Along-Track Error [m] (distance_traveled − s)
        self.absolute_track_errors = []  # Absolute Track Error [m] = hypot(CTE, along)
        self.relative_track_errors = []  # Relative Track Error [-] = ATE / długość GT
        self.speeds = []               # prędkość chwilowa [m/s]
        # (t, x, y, speed, cte, along, ate, rte)
        self.trajectory = []
        self.distance_traveled = 0.0
        self.prev_x = None
        self.prev_y = None

        self.max_progress_s = 0.0  # najdalej wzdłuż toru
        self.prev_progress_s = 0.0  # ostatni rzut (ciągłość na pętli)
        self.started = False
        self.left_start_zone = False  # trzeba opuścić strefę mety zanim można finiszować
        self.finished = False
        self.aborted = False
        self.fail_reason = ''

        self.t0 = None  # czas startu pomiaru (po ruszeniu)
        self.first_odom_time = None
        self.last_progress_time = None
        self.last_progress_ref_s = 0.0
        self.sample_count = 0

        ########### ROS: SUBSKRYPCJA I TIMER #########
        odom_topic = self.get_parameter('odom_topic').value
        self.create_subscription(Odometry, odom_topic, self.on_odom, 10)
        self.create_timer(report_period, self.on_report_timer)

        self.get_logger().info(
            f'Ewaluacja start ({self.controller_name}): '
            f'tor={self.track}, GT={csv_path}, długość={self.total_path_length:.1f} m, '
            f'temat={odom_topic}, raport co {report_period:.0f} s, max 1 okrążenie'
        )

    ########### CALLBACK ODOMETRII GT #########
    def on_odom(self, msg):
        if self.finished or self.aborted:
            return

        now = self.get_clock().now()
        if self.first_odom_time is None and now.nanoseconds > 0:
            self.first_odom_time = now

        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        # Prędkość z twist (jeśli pusta, licz z pozycji).
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        speed = math.hypot(vx, vy)

        # Dystans przebyty (łamana trajektoria).
        if self.prev_x is not None:
            self.distance_traveled += math.hypot(x - self.prev_x, y - self.prev_y)
        self.prev_x = x
        self.prev_y = y

        # Błąd poprzeczny i postęp wzdłuż GT (ciągły — bez skoku na koniec pętli).
        e_lat, s = lateral_error_and_progress(
            x, y, self.path, self.segment_lengths,
            prev_s=self.prev_progress_s,
        )
        self.prev_progress_s = s
        if s > self.max_progress_s:
            self.max_progress_s = s
        if self.started and self.max_progress_s >= self.last_progress_ref_s + self.stall_min_progress:
            self.last_progress_ref_s = self.max_progress_s
            self.last_progress_time = now

        dist_to_start = math.hypot(x - self.start_x, y - self.start_y)

        # Start pomiaru dopiero po odjechaniu od linii startu.
        if not self.started:
            if dist_to_start >= self.start_move_distance:
                self.started = True
                self.t0 = now
                self.last_progress_time = now
                self.last_progress_ref_s = self.max_progress_s
                self.get_logger().info('Pomiar rozpoczęty (pojazd odjechał od startu).')
            else:
                self.check_timeouts(now)
                return

        # Meta wolna dopiero po opuszczeniu strefy startu (start == meta na pętli).
        if not self.left_start_zone:
            if dist_to_start > self.lap_finish_radius:
                self.left_start_zone = True
                self.get_logger().info('Opuszczono strefę startu — liczę okrążenie.')

        # Along-Track: przebyty dystans vs postęp rzutu na GT.
        e_along = self.distance_traveled - s
        # Absolute Track Error: łączny błąd toru (poprzeczny + wzdłużny).
        e_ate = math.hypot(e_lat, e_along)
        # Relative Track Error: ATE względem długości toru GT.
        e_rte = e_ate / self.total_path_length if self.total_path_length > 1e-9 else 0.0

        self.lateral_errors.append(e_lat)
        self.along_track_errors.append(e_along)
        self.absolute_track_errors.append(e_ate)
        self.relative_track_errors.append(e_rte)
        self.speeds.append(speed)
        self.trajectory.append(
            (self.elapsed_seconds(), x, y, speed, e_lat, e_along, e_ate, e_rte)
        )
        self.sample_count += 1

        # Koniec okrążenia: był poza strefą + ≥90% toru + powrót do startu.
        progress_ok = self.max_progress_s >= (
            self.min_progress_ratio * self.total_path_length
        )
        distance_ok = self.distance_traveled >= (
            0.5 * self.total_path_length
        )
        near_start = dist_to_start <= self.lap_finish_radius
        if self.left_start_zone and progress_ok and distance_ok and near_start:
            self.finished = True
            self.get_logger().info('Wykryto koniec okrążenia.')
            self.print_final_report()
            self.save_results()
            if self.exit_on_finish and rclpy.ok():
                rclpy.shutdown()
            return

        self.check_timeouts(now)

    def check_timeouts(self, now):
        if self.finished or self.aborted or now.nanoseconds == 0:
            return
        if not self.started:
            if self.start_timeout > 0.0 and self.first_odom_time is not None:
                wait_s = (now - self.first_odom_time).nanoseconds / 1e9
                if wait_s >= self.start_timeout:
                    self.abort_run(
                        'start_timeout',
                        f'pojazd nie ruszył ze startu przez {wait_s:.1f} s symulacji',
                    )
            return

        if self.max_sim_time > 0.0 and self.elapsed_seconds() >= self.max_sim_time:
            self.abort_run(
                'sim_timeout',
                f'przekroczono limit czasu symulacji ({self.max_sim_time:.1f} s)',
            )
            return

        if self.stall_timeout > 0.0 and self.last_progress_time is not None:
            stalled_s = (now - self.last_progress_time).nanoseconds / 1e9
            if stalled_s >= self.stall_timeout:
                self.abort_run(
                    'stall',
                    f'brak postępu (>= {self.stall_min_progress:.2f} m) przez {stalled_s:.1f} s symulacji',
                )

    def abort_run(self, reason, detail=''):
        self.aborted = True
        self.fail_reason = reason
        self.get_logger().warn(f'Przerwano przejazd [{reason}]: {detail}')
        self.print_final_report()
        self.save_results()
        if self.exit_on_finish and rclpy.ok():
            rclpy.shutdown()

    ########### RAPORT CO 10 S #########
    def on_report_timer(self):
        if self.finished or self.aborted:
            return
        self.check_timeouts(self.get_clock().now())
        if self.aborted:
            return
        if not self.started or not self.lateral_errors:
            self.get_logger().info(
                f'[{self.controller_name}] czekam na ruch / dane z odom_gt...'
            )
            return
        self.print_partial_report()

    def elapsed_seconds(self):
        if self.t0 is None:
            return 0.0
        return (self.get_clock().now() - self.t0).nanoseconds / 1e9

    def _error_block(self, title, values, unit='m'):
        if not values:
            return (
                f'  -- {title} --\n'
                f'  RMSE [{unit}]            : 0.0000\n'
                f'  mean [{unit}]            : 0.0000\n'
                f'  max [{unit}]             : 0.0000\n'
                f'  min [{unit}]             : 0.0000\n'
            )
        return (
            f'  -- {title} --\n'
            f'  RMSE [{unit}]            : {rmse(values):.4f}\n'
            f'  mean [{unit}]            : {mean(values):.4f}\n'
            f'  max [{unit}]             : {max(values):.4f}\n'
            f'  min [{unit}]             : {min(values):.4f}\n'
        )

    def print_partial_report(self):
        e = self.lateral_errors
        along = self.along_track_errors
        ate = self.absolute_track_errors
        rte = self.relative_track_errors
        v = self.speeds
        self.get_logger().info(
            '---------- raport okresowy ----------\n'
            f'  controller     : {self.controller_name}\n'
            f'  czas [s]       : {self.elapsed_seconds():.1f}\n'
            f'  próbki         : {self.sample_count}\n'
            f'  Cross-Track Error (CTE) RMSE [m] : {rmse(e):.4f}\n'
            f'  Cross-Track Error (CTE) mean [m] : {mean(e):.4f}\n'
            f'  Along-Track Error RMSE [m]       : {rmse(along):.4f}\n'
            f'  Along-Track Error mean [m]       : {mean(along):.4f}\n'
            f'  Absolute Track Error (ATE) RMSE [m] : {rmse(ate):.4f}\n'
            f'  Absolute Track Error (ATE) mean [m] : {mean(ate):.4f}\n'
            f'  Relative Track Error (RTE) RMSE [-] : {rmse(rte):.6f}\n'
            f'  Relative Track Error (RTE) mean [-] : {mean(rte):.6f}\n'
            f'  velocity mean [m/s] : {mean(v):.3f}\n'
            f'  velocity max [m/s]  : {max(v):.3f}\n'
            f'  velocity min [m/s]  : {min(v):.3f}\n'
            f'  dystans [m]         : {self.distance_traveled:.2f}\n'
            f'  postęp toru [m]     : {self.max_progress_s:.2f} / {self.total_path_length:.2f}\n'
            f'------------------------------------'
        )

    ########### RAPORT KOŃCOWY #########
    def print_final_report(self):
        e = self.lateral_errors
        along = self.along_track_errors
        ate = self.absolute_track_errors
        rte = self.relative_track_errors
        v = self.speeds
        t = self.elapsed_seconds()
        avg_v = self.distance_traveled / t if t > 1e-6 else 0.0
        title = 'RAPORT KOŃCOWY (1 okrążenie)' if self.finished else 'RAPORT CZĘŚCIOWY'
        time_label = 'czas okrążenia [s]' if self.finished else 'czas pomiaru [s]'
        reason_line = f'  powód przerwania     : {self.fail_reason}\n' if self.fail_reason else ''

        self.get_logger().info(
            f'========== {title} ==========\n'
            f'  controller           : {self.controller_name}\n'
            f'{reason_line}'
            f'  {time_label:<21}: {t:.2f}\n'
            f'  próbki               : {self.sample_count}\n'
            f'{self._error_block("Cross-Track Error (CTE) — błąd poprzeczny", e, "m")}'
            f'{self._error_block("Along-Track Error — błąd wzdłużny (dystans − postęp GT)", along, "m")}'
            f'{self._error_block("Absolute Track Error (ATE) — hypot(CTE, along)", ate, "m")}'
            f'{self._error_block("Relative Track Error (RTE) — ATE / długość GT", rte, "-")}'
            f'  -- analiza szybkościowa --\n'
            f'  velocity mean (z twist): {mean(v):.3f} m/s\n'
            f'  velocity max           : {max(v) if v else 0.0:.3f} m/s\n'
            f'  velocity min           : {min(v) if v else 0.0:.3f} m/s\n'
            f'  dystans trajektorii    : {self.distance_traveled:.2f} m\n'
            f'  velocity średnia (s/t) : {avg_v:.3f} m/s\n'
            f'  długość GT             : {self.total_path_length:.2f} m\n'
            f'  max postęp na GT       : {self.max_progress_s:.2f} m\n'
            f'=================================================='
        )

    def save_results(self):
        if self.results_saved or not self.results_dir:
            return
        self.results_saved = True

        out_root = Path(self.results_dir)
        run_dir = out_root / self.run_name
        run_dir.mkdir(parents=True, exist_ok=True)

        traj_path = run_dir / 'trajectory.csv'
        with open(traj_path, 'w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            writer.writerow([
                't', 'x', 'y', 'speed',
                'cross_track_error_m', 'along_track_error_m',
                'absolute_track_error_m', 'relative_track_error',
            ])
            for row in self.trajectory:
                writer.writerow([f'{val:.6f}' for val in row])

        e = self.lateral_errors
        along = self.along_track_errors
        ate = self.absolute_track_errors
        rte = self.relative_track_errors
        v = self.speeds
        t = self.elapsed_seconds()
        avg_v = self.distance_traveled / t if t > 1e-6 else 0.0

        header = [
            'run_name', 'controller', 'path_source', 'track',
            'finished', 'lap_time_s',
            'cte_rmse_m', 'cte_mean_m', 'cte_max_m', 'cte_min_m',
            'along_track_rmse_m', 'along_track_mean_m',
            'along_track_max_m', 'along_track_min_m',
            'ate_rmse_m', 'ate_mean_m', 'ate_max_m', 'ate_min_m',
            'rte_rmse', 'rte_mean', 'rte_max', 'rte_min',
            'v_mean_mps', 'v_max_mps', 'v_avg_mps',
            'distance_m', 'progress_m', 'gt_length_m',
            'fail_reason',
        ]
        new_row = {
            'run_name': self.run_name,
            'controller': self.controller_name,
            'path_source': self.path_source,
            'track': self.track,
            'finished': str(int(self.finished)),
            'lap_time_s': f'{t:.3f}',
            'cte_rmse_m': f'{rmse(e):.5f}',
            'cte_mean_m': f'{mean(e):.5f}',
            'cte_max_m': f'{max(e) if e else 0.0:.5f}',
            'cte_min_m': f'{min(e) if e else 0.0:.5f}',
            'along_track_rmse_m': f'{rmse(along):.5f}',
            'along_track_mean_m': f'{mean(along):.5f}',
            'along_track_max_m': f'{max(along) if along else 0.0:.5f}',
            'along_track_min_m': f'{min(along) if along else 0.0:.5f}',
            'ate_rmse_m': f'{rmse(ate):.5f}',
            'ate_mean_m': f'{mean(ate):.5f}',
            'ate_max_m': f'{max(ate) if ate else 0.0:.5f}',
            'ate_min_m': f'{min(ate) if ate else 0.0:.5f}',
            'rte_rmse': f'{rmse(rte):.8f}',
            'rte_mean': f'{mean(rte):.8f}',
            'rte_max': f'{max(rte) if rte else 0.0:.8f}',
            'rte_min': f'{min(rte) if rte else 0.0:.8f}',
            'v_mean_mps': f'{mean(v):.4f}',
            'v_max_mps': f'{max(v) if v else 0.0:.4f}',
            'v_avg_mps': f'{avg_v:.4f}',
            'distance_m': f'{self.distance_traveled:.3f}',
            'progress_m': f'{self.max_progress_s:.3f}',
            'gt_length_m': f'{self.total_path_length:.3f}',
            'fail_reason': self.fail_reason,
        }

        summary_path = out_root / 'results.csv'
        existing = []
        if summary_path.is_file():
            with open(summary_path, newline='', encoding='utf-8') as f:
                existing = [
                    row for row in csv.DictReader(f)
                    if row.get('run_name') != self.run_name
                ]
        with open(summary_path, 'w', newline='', encoding='utf-8') as f:
            writer = csv.DictWriter(f, fieldnames=header)
            writer.writeheader()
            for row in existing:
                writer.writerow({k: row.get(k, '') for k in header})
            writer.writerow(new_row)

        self.get_logger().info(f'Zapisano wyniki do {summary_path} oraz {traj_path}')


########### MAIN #########
def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = EvaluateRun()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None and not node.finished and not node.aborted and node.lateral_errors:
            node.fail_reason = 'interrupted'
            node.get_logger().info('Przerwano przed końcem okrążenia — metryki częściowe:')
            node.print_final_report()
            node.save_results()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
