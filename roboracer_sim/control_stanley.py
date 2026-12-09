#!/usr/bin/env python3
import math

import rclpy
from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path as PathMsg
from nav_msgs.srv import GetPlan
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from visualization_msgs.msg import Marker


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_to_yaw(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class Stanley(Node):
    def __init__(self):
        super().__init__('control_stanley')

        self.declare_parameter('path_source', 'gt')  # gt | camera
        self.declare_parameter('odom_topic', '/odom_gt')

        self.path_source = str(self.get_parameter('path_source').value).lower()
        odom_topic = str(self.get_parameter('odom_topic').value)
        self.is_camera = self.path_source == 'camera'

        control_rate = self.declare_float('control_rate', 50.0)
        self.k = self.declare_float('k', 1.8 if self.is_camera else 1.6)
        self.ks = self.declare_float('ks', 0.3 if self.is_camera else 0.15)
        self.speed_min = self.declare_float('speed_min', 0.60 if self.is_camera else 0.80)
        self.speed_max = self.declare_float('speed_max', 2.0 if self.is_camera else 1.9)
        self.accel_limit = self.declare_float('accel_limit', 1.6 if self.is_camera else 0.8)
        self.decel_limit = self.declare_float('decel_limit', 5.0 if self.is_camera else 3.5)
        self.curve_gain = self.declare_float('curve_gain', 2.5 if self.is_camera else 2.2)
        self.ay_max = self.declare_float('max_lateral_accel', 0.6 if self.is_camera else 1.1)
        self.bend_alpha = self.declare_float('bend_alpha', 0.35)
        self.bend_deadband = self.declare_float('bend_deadband', 0.06)
        self.tangent_window = self.declare_float('tangent_window', 0.45)
        self.wheelbase = self.declare_float('wheelbase', 0.325)
        self.steering_limit = self.declare_float('steering_limit', 0.42)
        self.steering_rate_limit = self.declare_float('steering_rate_limit', 8.0)
        self.k_psi = self.declare_float('k_psi', 1.15)
        self.k_d_psi = self.declare_float('k_d_psi', 0.4 if self.is_camera else 0.12)
        self.k_ff = self.declare_float('k_ff', 0.0)
        self.ff_lookahead = self.declare_float('ff_lookahead', 0.85)
        self.ff_alpha = self.declare_float('ff_alpha', 0.40)
        self.lead_time = self.declare_float('lead_time', 0.0 if self.is_camera else 0.04)
        self.psi_alpha = self.declare_float('psi_alpha', 0.55 if self.is_camera else 1.0)
        self.d_psi_alpha = self.declare_float('d_psi_alpha', 0.25)
        self.k_yaw = self.declare_float('k_yaw', 0.0)
        self.vision_timeout = self.declare_float('vision_timeout', 0.5)
        self.odom_timeout = self.declare_float('odom_timeout', 0.5)

        self.x = None
        self.y = None
        self.yaw = None
        self.v = 0.0
        self.v_linear = 0.0
        self.yaw_rate = 0.0
        self.last_odom_time = None
        self.last_vision_time = None
        self.waypoints = []

        self.max_kappa = math.tan(self.steering_limit) / max(self.wheelbase, 1e-6)
        self.cmd_speed = self.speed_min
        self.prev_delta = 0.0
        self.bend_filt = 0.0
        self.kappa_filt = 0.0
        self.kappa_ff_filt = 0.0
        self.psi_filt = None
        self.prev_psi_filt = None
        self.d_psi_filt = 0.0
        self.last_time = None

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.target_pub = self.create_publisher(Marker, '/stanley/target', 10)
        self.line_pub = self.create_publisher(Marker, '/stanley/target_line', 10)

        if self.is_camera:
            self.create_subscription(
                PathMsg, '/perception/local_path', self.on_vision_path, 10
            )
            self.get_logger().info(
                'Stanley: najbliższy punkt z kamery (/perception/local_path)'
            )
        else:
            self.waypoints = self.load_waypoints_gt()
            if not self.waypoints:
                raise RuntimeError('Serwis /track/get_path nie zwrócił waypointów.')
            self.get_logger().info('Stanley: waypointy z GT (/track/get_path)')

        self.create_subscription(Odometry, odom_topic, self.on_odom, 10)
        self.create_timer(1.0 / max(control_rate, 1.0), self.control_loop)

    def declare_float(self, name: str, default: float) -> float:
        self.declare_parameter(name, float(default))
        return float(self.get_parameter(name).value)

    def load_waypoints_gt(self):
        client = self.create_client(GetPlan, '/track/get_path')
        while rclpy.ok() and not client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Czekam na serwis /track/get_path...')

        future = client.call_async(GetPlan.Request())
        rclpy.spin_until_future_complete(self, future)
        result = future.result()
        if result is None:
            raise RuntimeError('Nie udało się pobrać ścieżki z /track/get_path')

        return [
            (p.pose.position.x, p.pose.position.y) for p in result.plan.poses
        ]

    def on_vision_path(self, msg: PathMsg):
        self.waypoints = [
            (p.pose.position.x, p.pose.position.y) for p in msg.poses
        ]
        self.last_vision_time = self.get_clock().now()

    def on_odom(self, msg: Odometry):
        pose = msg.pose.pose
        self.x = pose.position.x
        self.y = pose.position.y
        self.yaw = quaternion_to_yaw(pose.orientation)
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        self.v_linear = vx
        self.v = math.hypot(vx, vy)
        self.yaw_rate = msg.twist.twist.angular.z
        self.last_odom_time = self.get_clock().now()

    def _is_fresh(self, stamp, timeout_sec: float) -> bool:
        if stamp is None:
            return False
        return (self.get_clock().now() - stamp).nanoseconds / 1e9 <= timeout_sec

    def publish_cmd(self, linear_x: float, angular_z: float):
        msg = Twist()
        msg.linear.x = float(linear_x)
        msg.angular.z = float(angular_z)
        self.cmd_pub.publish(msg)

    def stop(self):
        self.publish_cmd(0.0, 0.0)

    def publish_target(self, frame_id: str, start, target):
        stamp = self.get_clock().now().to_msg()

        marker = Marker()
        marker.header.frame_id = frame_id
        marker.header.stamp = stamp
        marker.ns = 'stanley'
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = float(target[0])
        marker.pose.position.y = float(target[1])
        marker.pose.position.z = 0.15
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.25
        marker.scale.y = 0.25
        marker.scale.z = 0.25
        marker.color.r = 1.0
        marker.color.a = 1.0
        self.target_pub.publish(marker)

        line = Marker()
        line.header.frame_id = frame_id
        line.header.stamp = stamp
        line.ns = 'stanley'
        line.id = 1
        line.type = Marker.LINE_STRIP
        line.action = Marker.ADD
        line.pose.orientation.w = 1.0
        line.scale.x = 0.035
        line.color.g = 1.0
        line.color.a = 1.0

        p_start = Point()
        p_start.x = float(start[0])
        p_start.y = float(start[1])
        p_start.z = 0.1

        p_end = Point()
        p_end.x = float(target[0])
        p_end.y = float(target[1])
        p_end.z = 0.1

        line.points = [p_start, p_end]
        self.line_pub.publish(line)

    def _reset_state(self):
        self.cmd_speed = self.speed_min
        self.prev_delta = 0.0
        self.bend_filt = 0.0
        self.kappa_filt = 0.0
        self.kappa_ff_filt = 0.0
        self.psi_filt = None
        self.prev_psi_filt = None
        self.d_psi_filt = 0.0
        self.last_time = None

    @staticmethod
    def _point_at_distance(
        waypoints,
        start_idx: int,
        dist_m: float,
        forward: bool = True,
        closed: bool = False,
    ):
        px, py = waypoints[start_idx]
        n = len(waypoints)
        if closed:
            step = 1 if forward else -1
            indices = ((start_idx + step * k) % n for k in range(1, n))
        elif forward:
            indices = range(start_idx + 1, n)
        else:
            indices = range(start_idx - 1, -1, -1)

        prev_x, prev_y, prev_d = px, py, 0.0
        tx, ty = px, py
        for j in indices:
            wx, wy = waypoints[j]
            d = math.hypot(wx - px, wy - py)
            if d >= dist_m:
                if d > prev_d + 1e-9 and prev_d < dist_m:
                    ratio = (dist_m - prev_d) / (d - prev_d)
                    return (
                        prev_x + ratio * (wx - prev_x),
                        prev_y + ratio * (wy - prev_y),
                    )
                return wx, wy
            tx, ty = wx, wy
            prev_x, prev_y, prev_d = wx, wy, d
        return tx, ty

    @staticmethod
    def _arc_tangent(waypoints, start_idx: int, window_m: float) -> float:
        px, py = waypoints[start_idx]
        forward = start_idx + 1 < len(waypoints)
        tx, ty = Stanley._point_at_distance(
            waypoints, start_idx, window_m, forward=forward, closed=False
        )
        dx, dy = (tx - px, ty - py) if forward else (px - tx, py - ty)
        return math.atan2(dy, dx)

    def _curvature_to_point(
        self, px: float, py: float, theta_p: float, lx: float, ly: float
    ) -> float:
        dx, dy = lx - px, ly - py
        local_y = -math.sin(theta_p) * dx + math.cos(theta_p) * dy
        return clamp(
            2.0 * local_y / max(dx * dx + dy * dy, 0.04),
            -self.max_kappa,
            self.max_kappa,
        )

    def compute_speed(
        self,
        delta: float,
        e: float,
        bend: float,
        kappa: float,
        dt: float,
        straight_ok: bool = True,
    ) -> float:
        """Odporne na szum przyspieszanie na prostych oraz kontrolowane hamowanie przed zakrętem."""
        if self.last_time is None:
            self.bend_filt = bend
            self.kappa_filt = abs(kappa)
        else:
            alpha = clamp(self.bend_alpha, 0.05, 1.0)
            self.bend_filt = alpha * bend + (1.0 - alpha) * self.bend_filt
            self.kappa_filt = alpha * abs(kappa) + (1.0 - alpha) * self.kappa_filt

        if not straight_ok:
            target_speed = self.speed_min
        else:
            bend_eff = max(0.0, self.bend_filt - self.bend_deadband)
            turn_intensity = 0.8 * abs(delta) + self.curve_gain * bend_eff + 1.2 * abs(e)
            v_bend = self.speed_min + (self.speed_max - self.speed_min) / (
                1.0 + 2.5 * turn_intensity * turn_intensity
            )
            v_curve = math.sqrt(self.ay_max / max(self.kappa_filt, 1e-6))
            target_speed = clamp(min(v_bend, v_curve), self.speed_min, self.speed_max)

        if target_speed > self.cmd_speed:
            self.cmd_speed = min(
                target_speed, self.cmd_speed + self.accel_limit * dt
            )
        else:
            self.cmd_speed = max(
                target_speed, self.cmd_speed - self.decel_limit * dt
            )
        return self.cmd_speed

    def _compute_camera_state(self):
        if not self.waypoints or not self._is_fresh(self.last_vision_time, self.vision_timeout):
            return None

        # Lokalna ścieżka w base_footprint: punkt odniesienia przed przednią osią
        # (kompensacja opóźnień lead_time * v) + styczna po stałym oknie długości łuku.
        theta = 0.0
        v = abs(self.v_linear) if self.last_odom_time is not None else self.cmd_speed
        fx = self.wheelbase + max(0.0, self.lead_time) * v
        fy = 0.0

        i = min(
            range(len(self.waypoints)),
            key=lambda j: math.hypot(
                fx - self.waypoints[j][0], fy - self.waypoints[j][1]
            ),
        )
        px, py = self.waypoints[i]

        if len(self.waypoints) == 1:
            psi = math.atan2(py - fy, px - fx)
            e = 0.0
            bend = abs(psi)
            kappa_signed = 0.0
            kappa_preview = 0.0
            straight_ok = False
        else:
            theta_p = self._arc_tangent(self.waypoints, i, self.tangent_window)
            psi = wrap_angle(theta_p - theta)
            e = (fx - px) * math.sin(theta_p) - (fy - py) * math.cos(theta_p)

            far_x, far_y = self.waypoints[-1]
            far_angle = abs(math.atan2(far_y, far_x))
            far_tan = math.atan2(far_y - py, far_x - px)
            bend = max(far_angle, abs(wrap_angle(far_tan - theta_p)))

            if len(self.waypoints) >= 3:
                lx, ly = self._point_at_distance(
                    self.waypoints, i, self.ff_lookahead, forward=True, closed=False
                )
                kappa_signed = self._curvature_to_point(px, py, theta_p, lx, ly)
            else:
                kappa_signed = 0.0
            kappa_far = self._curvature_to_point(px, py, theta_p, far_x, far_y)
            kappa_preview = max(abs(kappa_signed), abs(kappa_far))
            straight_ok = len(self.waypoints) >= 4

        return (
            psi, e, bend, kappa_signed, kappa_preview,
            straight_ok, v, (fx, fy), (px, py), 'base_footprint',
        )

    def _compute_gt_state(self):
        if len(self.waypoints) < 2 or not self._is_fresh(self.last_odom_time, self.odom_timeout):
            return None

        theta, v = self.yaw, self.v
        lead = self.wheelbase + max(0.0, self.lead_time) * v
        fx = self.x + lead * math.cos(theta)
        fy = self.y + lead * math.sin(theta)

        n = len(self.waypoints)
        i = min(
            range(n),
            key=lambda j: math.hypot(
                fx - self.waypoints[j][0], fy - self.waypoints[j][1]
            ),
        )
        px, py = self.waypoints[i]
        nx, ny = self.waypoints[(i + 1) % n]
        theta_p = math.atan2(ny - py, nx - px)

        psi = wrap_angle(theta_p - theta)
        e = (fx - px) * math.sin(theta_p) - (fy - py) * math.cos(theta_p)

        lx, ly = self._point_at_distance(
            self.waypoints, i, self.ff_lookahead, forward=True, closed=True
        )
        kappa_signed = self._curvature_to_point(px, py, theta_p, lx, ly)

        bend = 0.0
        kappa_preview = abs(kappa_signed)
        for step_ahead in (6, 14, 24):
            j1 = (i + step_ahead) % n
            j2 = (i + step_ahead + 2) % n
            t_ahead = math.atan2(
                self.waypoints[j2][1] - self.waypoints[j1][1],
                self.waypoints[j2][0] - self.waypoints[j1][0],
            )
            d_heading = abs(wrap_angle(t_ahead - theta_p))
            bend = max(bend, d_heading)
            dist_ahead = math.hypot(
                self.waypoints[j1][0] - px, self.waypoints[j1][1] - py
            )
            kappa_preview = max(
                kappa_preview, min(self.max_kappa, d_heading / max(dist_ahead, 0.25))
            )

        return (
            psi, e, bend, kappa_signed, kappa_preview,
            True, v, (fx, fy), (px, py), 'odom_gt',
        )

    def control_loop(self):
        state = (
            self._compute_camera_state()
            if self.is_camera
            else self._compute_gt_state()
        )
        if state is None:
            self._reset_state()
            self.stop()
            return

        (
            psi, e, bend, kappa_signed, kappa_preview,
            straight_ok, v, front_pos, target_pos, frame_id,
        ) = state

        now = self.get_clock().now()
        dt = 0.0 if self.last_time is None else max(
            0.0, (now - self.last_time).nanoseconds / 1e9
        )

        if self.psi_filt is None:
            self.psi_filt = psi
            self.d_psi_filt = 0.0
        else:
            p_alpha = clamp(self.psi_alpha, 0.05, 1.0)
            self.psi_filt = wrap_angle(
                self.psi_filt + p_alpha * wrap_angle(psi - self.psi_filt)
            )
            if dt > 1e-4 and self.prev_psi_filt is not None:
                d_psi_raw = clamp(
                    wrap_angle(self.psi_filt - self.prev_psi_filt) / dt,
                    -3.0,
                    3.0,
                )
                d_alpha = clamp(self.d_psi_alpha, 0.05, 1.0)
                self.d_psi_filt = (
                    d_alpha * d_psi_raw + (1.0 - d_alpha) * self.d_psi_filt
                )
        self.prev_psi_filt = self.psi_filt

        if self.last_time is None:
            self.kappa_ff_filt = kappa_signed
        else:
            f_alpha = clamp(self.ff_alpha, 0.05, 1.0)
            self.kappa_ff_filt = (
                f_alpha * kappa_signed + (1.0 - f_alpha) * self.kappa_ff_filt
            )

        delta_ff = self.k_ff * math.atan(self.wheelbase * self.kappa_ff_filt)
        delta = (
            delta_ff
            + self.k_psi * self.psi_filt
            + self.k_d_psi * self.d_psi_filt
            + math.atan2(self.k * e, self.ks + v)
        )
        if self.k_yaw > 0.0 and self.last_odom_time is not None:
            delta += self.k_yaw * (v * self.kappa_ff_filt - self.yaw_rate)
        delta = clamp(delta, -self.steering_limit, self.steering_limit)

        if self.steering_rate_limit > 0.0 and dt > 0.0:
            max_step = self.steering_rate_limit * dt
            delta = clamp(delta, self.prev_delta - max_step, self.prev_delta + max_step)
        self.prev_delta = delta

        speed = self.compute_speed(
            delta, e, bend, kappa_preview, dt, straight_ok=straight_ok
        )
        self.last_time = now

        self.publish_cmd(speed, speed * math.tan(delta) / self.wheelbase)
        self.publish_target(frame_id, front_pos, target_pos)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Stanley()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.stop()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
