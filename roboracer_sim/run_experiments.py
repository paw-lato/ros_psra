#!/usr/bin/env python3
"""Automatyczny runner serii eksperymentów z config/experiments.yaml."""

import argparse
import csv
from datetime import datetime
import fnmatch
import itertools
import os
from pathlib import Path
import shlex
import signal
import subprocess
import threading
import time

import yaml


CLEANUP_PATTERNS = (
    'gz sim',
    'ruby /opt/ros/jazzy/opt/gz_tools_vendor/bin/gz',
    'ros2 launch roboracer_sim experiment.launch.py',
    'control_stanley',
    'pure_pursuit',
    'roboracer_pid',
    'heading_pid',
    'line_perception',
    'evaluate_run',
    'parameter_bridge',
    'robot_state_publisher',
    'track_viz',
    'ros_gz_sim',
)


JETSON_CLEANUP_PATTERNS = (
    'hil_jetson.launch.py',
    'line_perception',
    'control_stanley',
    'pure_pursuit',
    'roboracer_pid',
    'heading_pid',
)


def _remote_ws_expr(ws: str) -> str:
    """Buduje bezpieczne wyrażenie bash dla ścieżki workspace'a na Jetsonie (obsługuje ~)."""
    ws = ws.strip()
    if ws == '~':
        return '"$HOME"'
    if ws.startswith('~/'):
        return f'"$HOME/"{shlex.quote(ws[2:])}'
    return shlex.quote(ws)


class JetsonHilSession:
    """Zarządza jednym połączeniem SSH ControlMaster z Jetsonem podczas serii HIL."""

    def __init__(
        self,
        target: str,
        ws: str,
        domain_id: int,
        camera_topic: str = '/camera/color/image_raw',
        odom_topic: str = '/odom_gt',
    ):
        self.target = target
        self.ws = ws
        self.domain_id = int(domain_id)
        self.camera_topic = camera_topic
        self.odom_topic = odom_topic
        self.socket_path = Path(f'/tmp/roboracer_hil_ssh_{os.getpid()}.sock')
        self._connected = False

    def _ssh_base(self) -> list[str]:
        return [
            'ssh',
            '-o', f'ControlPath={self.socket_path}',
            '-o', 'ControlMaster=no',
            '-o', 'ServerAliveInterval=15',
            '-o', 'ServerAliveCountMax=3',
            self.target,
        ]

    def connect(self):
        if self.socket_path.exists():
            self.socket_path.unlink()

        print(f'[HIL/SSH] Łączę z {self.target} (hasło, jeśli wymagane, tylko raz)...')
        master_cmd = [
            'ssh',
            '-M',
            '-S', str(self.socket_path),
            '-o', 'ControlPersist=no',
            '-o', 'ServerAliveInterval=15',
            '-o', 'ServerAliveCountMax=3',
            '-o', 'ConnectTimeout=10',
            '-fN',
            self.target,
        ]
        res = subprocess.run(master_cmd)
        if res.returncode != 0:
            raise SystemExit(
                f'Nie udało się połączyć przez SSH z {self.target} (kod {res.returncode}).'
            )
        self._connected = True

        # Weryfikacja workspace'a i obecności hil_jetson.launch.py na Jetsonie.
        ws_expr = _remote_ws_expr(self.ws)
        check_script = (
            f'WS={ws_expr}\n'
            'if [ ! -f "$WS/install/setup.bash" ]; then\n'
            '  echo "ERR_NO_WS:$WS" >&2\n'
            '  exit 10\n'
            'fi\n'
            'source /opt/ros/jazzy/setup.bash\n'
            'source "$WS/install/setup.bash"\n'
            'PREFIX="$(ros2 pkg prefix roboracer_sim 2>/dev/null || true)"\n'
            'if [ -z "$PREFIX" ]; then\n'
            '  echo "ERR_NO_PKG:$WS" >&2\n'
            '  exit 12\n'
            'fi\n'
            'SHARE="$PREFIX/share/roboracer_sim"\n'
            'if [ ! -f "$SHARE/launch/hil_jetson.launch.py" ]; then\n'
            '  echo "ERR_NO_LAUNCH:$SHARE" >&2\n'
            '  exit 11\n'
            'fi\n'
            'echo "OK:$SHARE"\n'
        )
        check = subprocess.run(
            self._ssh_base() + ['bash -s'],
            input=check_script,
            text=True,
            capture_output=True,
        )
        if check.returncode != 0:
            self.close()
            stderr = (check.stderr or '').strip()
            if 'ERR_NO_WS:' in stderr:
                raise SystemExit(
                    f'Brak zbudowanego workspace\'a na Jetsonie ({self.ws}). '
                    f'Ustaw poprawny --hil-ws albo zbuduj pakiet na Jetsonie.\n{stderr}'
                )
            if 'ERR_NO_PKG:' in stderr:
                raise SystemExit(
                    f'W workspace {self.ws} na Jetsonie brakuje pakietu roboracer_sim.\n'
                    f'Zbuduj go na Jetsonie:\n'
                    f'  cd {self.ws} && colcon build --symlink-install --packages-select roboracer_sim'
                )
            if 'ERR_NO_LAUNCH:' in stderr:
                raise SystemExit(
                    'Na Jetsonie brakuje pliku hil_jetson.launch.py w zainstalowanym pakiecie roboracer_sim.\n'
                    'Zaktualizuj kod i przebuduj na Jetsonie:\n'
                    f'  cd {self.ws}/src/roboracer_sim && git pull\n'
                    f'  cd {self.ws} && colcon build --symlink-install --packages-select roboracer_sim'
                )
            raise SystemExit(
                f'Weryfikacja środowiska ROS 2 na Jetsonie nie powiodła się:\n{stderr}'
            )
        print(f'[HIL/SSH] Połączono z {self.target} (ROS_DOMAIN_ID={self.domain_id}, {check.stdout.strip()})')

    def upload_params(self, local_path: Path, remote_path: str):
        subprocess.run(
            self._ssh_base() + [f'cat > {shlex.quote(remote_path)}'],
            input=local_path.read_bytes(),
            check=True,
        )

    def cleanup(self, label: str = '', wait_sec: float = 10.0):
        if not self._connected:
            return
        prefix = f'[{label}] ' if label else ''
        remote_py = f"""
import os, signal, subprocess, time
patterns = {JETSON_CLEANUP_PATTERNS!r}
my_pids = {{os.getpid(), os.getppid()}}
def find_matches():
    out = subprocess.check_output(['ps', '-eo', 'pid,args'], text=True)
    found = []
    for line in out.splitlines()[1:]:
        parts = line.strip().split(None, 1)
        if len(parts) < 2:
            continue
        try:
            pid = int(parts[0])
        except ValueError:
            continue
        args = parts[1]
        if pid in my_pids or 'sshd' in args:
            continue
        if any(p in args for p in patterns):
            found.append(pid)
    return found

pids = find_matches()
if not pids:
    print('clean')
    raise SystemExit(0)
for pid in pids:
    try:
        os.kill(pid, signal.SIGINT)
    except ProcessLookupError:
        pass
deadline = time.time() + {float(wait_sec)}
while time.time() < deadline:
    if not find_matches():
        print(f'stopped_sigint:{{len(pids)}}')
        raise SystemExit(0)
    time.sleep(0.3)
rem = find_matches()
for pid in rem:
    try:
        os.kill(pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
time.sleep(0.5)
print(f'stopped_sigkill:{{len(rem)}}')
"""
        res = subprocess.run(
            self._ssh_base() + ['python3 -'],
            input=remote_py,
            text=True,
            capture_output=True,
        )
        status = (res.stdout or '').strip() or f'rc={res.returncode}'
        print(f'{prefix}[JETSON] Cleanup: {status}')

    def start_nodes(
        self,
        controller: str,
        path_source: str,
        remote_params_path: str,
    ) -> tuple[subprocess.Popen, threading.Thread]:
        ws_expr = _remote_ws_expr(self.ws)
        remote_cmd = (
            f'export ROS_DOMAIN_ID={self.domain_id} && '
            'export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET && '
            'unset ROS_LOCALHOST_ONLY && '
            'source /opt/ros/jazzy/setup.bash && '
            f'source {ws_expr}/install/setup.bash && '
            'exec ros2 launch roboracer_sim hil_jetson.launch.py '
            f'controller:={shlex.quote(controller)} '
            f'path_source:={shlex.quote(path_source)} '
            'use_sim_time:=true '
            f'params_file:={shlex.quote(remote_params_path)} '
            f'camera_topic:={shlex.quote(self.camera_topic)} '
            f'odom_topic:={shlex.quote(self.odom_topic)}'
        )
        proc = subprocess.Popen(
            self._ssh_base() + [f'bash -c {shlex.quote(remote_cmd)}'],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
            start_new_session=True,
        )

        def _stream():
            assert proc.stdout is not None
            try:
                for line in proc.stdout:
                    print(f'[JETSON] {line}', end='', flush=True)
            except Exception:
                pass

        thread = threading.Thread(target=_stream, daemon=True)
        thread.start()
        return proc, thread

    def stop_nodes(self, proc, thread, label: str):
        self.cleanup(label=label)
        if proc is not None and proc.poll() is None:
            try:
                proc.wait(timeout=8.0)
            except subprocess.TimeoutExpired:
                stop_process_group(proc, f'{label}/JETSON', soft_timeout=3.0)
        if thread is not None:
            thread.join(timeout=2.0)

    def close(self):
        if self._connected:
            subprocess.run(
                ['ssh', '-S', str(self.socket_path), '-O', 'exit', self.target],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            self._connected = False
        if self.socket_path.exists():
            try:
                self.socket_path.unlink()
            except OSError:
                pass


def default_config_path() -> Path:
    local_cfg = Path(__file__).resolve().parent.parent / 'config' / 'experiments.yaml'
    if local_cfg.is_file():
        return local_cfg
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory('roboracer_sim')) / 'config' / 'experiments.yaml'
    except Exception:
        return local_cfg


def default_results_root() -> Path:
    pkg_root = Path(__file__).resolve().parent.parent
    if (pkg_root / 'config' / 'experiments.yaml').is_file():
        return pkg_root / 'experiment_results'
    cwd_pkg = Path.cwd() / 'roboracer_sim'
    if (cwd_pkg / 'config' / 'experiments.yaml').is_file():
        return cwd_pkg / 'experiment_results'
    return Path.cwd() / 'experiment_results'


def write_ros_params_yaml(path: Path, params: dict):
    path.parent.mkdir(parents=True, exist_ok=True)
    normalized = {
        k: (float(v) if isinstance(v, int) and not isinstance(v, bool) else v)
        for k, v in (params or {}).items()
    }
    payload = {'/**': {'ros__parameters': normalized}}
    path.write_text(yaml.safe_dump(payload, sort_keys=False), encoding='utf-8')


def _parse_scalar(raw: str):
    return yaml.safe_load(raw.strip())


def parse_set_overrides(items: list[str]) -> dict:
    overrides = {}
    for item in items or []:
        if '=' not in item:
            raise SystemExit(f'Nieprawidłowy format --set "{item}" (oczekiwano KLUCZ=WARTOŚĆ)')
        key, val = item.split('=', 1)
        overrides[key.strip()] = _parse_scalar(val)
    return overrides


def parse_grid_overrides(items: list[str]) -> dict:
    grid = {}
    for item in items or []:
        if '=' not in item:
            raise SystemExit(f'Nieprawidłowy format --grid "{item}" (oczekiwano KLUCZ=W1,W2,...)')
        key, raw_vals = item.split('=', 1)
        vals = [_parse_scalar(v) for v in raw_vals.split(',') if v.strip()]
        if not vals:
            raise SystemExit(f'Pusta lista wartości w --grid "{item}"')
        grid[key.strip()] = vals
    return grid


def _fmt_val(v) -> str:
    if isinstance(v, bool):
        return 'true' if v else 'false'
    if isinstance(v, float):
        return f'{v:g}'
    return str(v).replace(' ', '_').replace('/', '_')


def expand_experiments(
    experiments: list[dict],
    cli_set: dict | None = None,
    cli_grid: dict | None = None,
) -> list[dict]:
    """Rozwija parametry i siatkę (YAML `grid:` oraz CLI `--set`/`--grid`)."""
    cli_set = cli_set or {}
    cli_grid = cli_grid or {}
    expanded = []
    seen_names: dict[str, int] = {}

    def _unique_name(base: str) -> str:
        count = seen_names.get(base, 0) + 1
        seen_names[base] = count
        return base if count == 1 else f'{base}_{count}'

    for exp in experiments:
        base_params = dict(exp.get('params') or {})
        base_params.update(cli_set)

        grid = dict(exp.get('grid') or {})
        for k, vals in cli_grid.items():
            grid[k] = list(vals)

        clean_grid = {}
        for k, vals in grid.items():
            seq = list(vals) if isinstance(vals, (list, tuple)) else [vals]
            if not seq:
                raise SystemExit(f'Pusta siatka dla parametru "{k}" w "{exp.get("name")}"')
            clean_grid[str(k)] = seq

        base_exp = {k: v for k, v in exp.items() if k not in ('params', 'grid')}
        if not clean_grid:
            item = dict(base_exp)
            item['name'] = _unique_name(str(exp['name']))
            item['params'] = base_params
            expanded.append(item)
            continue

        keys = list(clean_grid.keys())
        for combo in itertools.product(*(clean_grid[k] for k in keys)):
            merged = dict(base_params)
            suffix_parts = []
            for k, v in zip(keys, combo):
                merged[k] = v
                suffix_parts.append(f'{k}{_fmt_val(v)}')
            item = dict(base_exp)
            item['name'] = _unique_name(f"{exp['name']}__{'_'.join(suffix_parts)}")
            item['params'] = merged
            expanded.append(item)

    return expanded


def filter_experiments(
    experiments: list[dict],
    controllers: str = '',
    only: str = '',
) -> list[dict]:
    result = list(experiments)
    if controllers:
        wanted_ctrls = {c.strip() for c in controllers.split(',') if c.strip()}
        result = [e for e in result if e.get('controller') in wanted_ctrls]
    if only:
        patterns = [p.strip() for p in only.split(',') if p.strip()]
        result = [
            e for e in result
            if any(fnmatch.fnmatchcase(str(e['name']), pat) for pat in patterns)
        ]
    return result


def load_existing_statuses(results_dir: Path) -> dict[str, bool]:
    summary_path = results_dir / 'results.csv'
    if not summary_path.is_file():
        return {}
    with open(summary_path, newline='', encoding='utf-8') as f:
        return {
            row['run_name']: (row.get('finished') == '1')
            for row in csv.DictReader(f)
            if row.get('run_name')
        }


def _pgrep_matching():
    try:
        out = subprocess.check_output(['ps', '-eo', 'pid,args'], text=True)
    except Exception:
        return []
    matches = []
    for line in out.splitlines()[1:]:
        parts = line.strip().split(None, 1)
        if len(parts) < 2:
            continue
        pid_s, args = parts
        if not any(pat in args for pat in CLEANUP_PATTERNS):
            continue
        # Nie zabijaj samego runnera ani sesji SSH do Jetsona.
        if 'run_experiments' in args or args.startswith('ssh ') or '/ssh ' in args:
            continue
        try:
            matches.append((int(pid_s), args))
        except ValueError:
            continue
    return matches


def cleanup_simulation(label: str = '', wait_sec: float = 20.0):
    """Agresywnie zabija Gazebo/ROS z poprzedniego przebiegu i czeka aż znikną."""
    prefix = f'[{label}] ' if label else ''
    matches = _pgrep_matching()
    if not matches:
        print(f'{prefix}Cleanup: brak wiszących procesów Gazebo/ROS')
        return

    print(f'{prefix}Cleanup: SIGINT dla {len(matches)} procesów...')
    for pid, _ in matches:
        try:
            os.kill(pid, signal.SIGINT)
        except ProcessLookupError:
            pass

    deadline = time.time() + wait_sec
    while time.time() < deadline:
        remaining = _pgrep_matching()
        if not remaining:
            print(f'{prefix}Cleanup: środowisko czyste')
            time.sleep(1.0)
            return
        time.sleep(0.5)

    remaining = _pgrep_matching()
    if remaining:
        print(f'{prefix}Cleanup: SIGKILL dla {len(remaining)} procesów...')
        for pid, _ in remaining:
            try:
                os.kill(pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        time.sleep(1.0)
    print(f'{prefix}Cleanup: zakończony')


def stop_process_group(proc, label: str, soft_timeout: float = 15.0):
    if proc.poll() is not None:
        return
    print(f'[{label}] Zamykam grupę procesów (SIGINT)...')
    try:
        os.killpg(proc.pid, signal.SIGINT)
    except ProcessLookupError:
        return
    try:
        proc.wait(timeout=soft_timeout)
        return
    except subprocess.TimeoutExpired:
        pass
    print(f'[{label}] Escalacja do SIGKILL...')
    try:
        os.killpg(proc.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    proc.wait()


def _build_pc_env(hil_mode: bool, domain_id: int | None):
    if not hil_mode and domain_id is None:
        return None
    env = os.environ.copy()
    if domain_id is not None:
        env['ROS_DOMAIN_ID'] = str(domain_id)
    env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'SUBNET'
    env.pop('ROS_LOCALHOST_ONLY', None)
    return env


def run_single(
    exp: dict,
    defaults: dict,
    results_dir: Path,
    hil_mode: bool = False,
    hil_session: JetsonHilSession | None = None,
    hil_domain: int | None = None,
    hil_ws: str = '~/PSRiA/AdamekLatoGlodKur',
    hil_camera_topic: str = '/camera/color/image_raw',
    hil_odom_topic: str = '/odom_gt',
    hil_start_delay: float = 3.0,
    no_prompt: bool = False,
):
    name = str(exp['name'])
    controller = str(exp['controller'])
    easy = bool(exp.get('easy', defaults.get('easy', True)))
    path_source = str(exp.get('path_source', defaults.get('path_source', 'camera')))
    gui = bool(exp.get('gui', defaults.get('gui', False)))
    rviz = bool(exp.get('rviz', defaults.get('rviz', False)))
    rtf = float(exp.get('rtf', defaults.get('rtf', 1.0)))
    timeout_sec = float(exp.get('timeout_sec', defaults.get('timeout_sec', 180.0)))
    max_sim_time = float(exp.get('max_sim_time', defaults.get('max_sim_time', 300.0)))
    stall_timeout = float(exp.get('stall_timeout', defaults.get('stall_timeout', 15.0)))
    start_timeout = float(exp.get('start_timeout', defaults.get('start_timeout', 30.0)))

    run_dir = results_dir / name
    params_path = run_dir / 'params.yaml'
    write_ros_params_yaml(params_path, exp.get('params', {}))

    # Usuń starą trajektorię tego run_name, żeby nie mieszać wyników.
    traj = run_dir / 'trajectory.csv'
    if traj.is_file():
        traj.unlink()

    cleanup_simulation(label=name)
    if hil_session is not None:
        hil_session.cleanup(label=name)

    cmd = [
        'ros2', 'launch', 'roboracer_sim', 'experiment.launch.py',
        f'controller:={controller}',
        f'easy:={"true" if easy else "false"}',
        f'path_source:={path_source}',
        f'hil:={"true" if hil_mode else "false"}',
        f'gui:={"true" if gui else "false"}',
        f'rviz:={"true" if rviz else "false"}',
        f'rtf:={rtf}',
        f'params_file:={params_path}',
        f'run_name:={name}',
        f'results_dir:={results_dir}',
        'exit_on_finish:=true',
        f'max_sim_time:={max_sim_time}',
        f'stall_timeout:={stall_timeout}',
        f'start_timeout:={start_timeout}',
    ]

    mode_tag = (
        f'HIL/SSH({hil_session.target})'
        if hil_session is not None
        else ('HIL/manual' if hil_mode else 'PC')
    )
    print(f'\n=== [{name}] mode={mode_tag}, controller={controller}, path_source={path_source}, rtf={rtf} ===')
    print(' '.join(cmd))

    # Tryb ręczny HIL (bez SSH): pokaż gotową komendę dla Jetsona.
    if hil_mode and hil_session is None:
        dom = hil_domain if hil_domain is not None else int(os.environ.get('ROS_DOMAIN_ID', '0'))
        base_name = name.split('__', 1)[0]
        print('\n--- Uruchom na Jetsonie ---')
        print(f'cd {hil_ws} && export ROS_DOMAIN_ID={dom} && source /opt/ros/jazzy/setup.bash && source install/setup.bash')
        print(
            f'ros2 launch roboracer_sim hil_jetson.launch.py '
            f'controller:={controller} path_source:={path_source} '
            f'experiment:={base_name} use_sim_time:=true '
            f'camera_topic:={hil_camera_topic} odom_topic:={hil_odom_topic}'
        )
        if exp.get('params'):
            p_str = ', '.join(f'{k}={v}' for k, v in exp['params'].items())
            print(f'# Parametry tego przebiegu ({params_path}): {p_str}')
        print('---------------------------')
        if not no_prompt:
            input('>>> Uruchom powyższe na Jetsonie i wciśnij Enter, aby wystartować symulację na PC... ')

    pc_env = _build_pc_env(hil_mode, hil_domain)
    proc = subprocess.Popen(cmd, env=pc_env, start_new_session=True)
    jetson_proc = None
    jetson_thread = None

    try:
        if hil_session is not None:
            # Poczekaj chwilę, aż Gazebo/mostek na PC wystartuje, potem odpal Jetsona.
            delay_end = time.time() + max(0.0, hil_start_delay)
            while time.time() < delay_end:
                if proc.poll() is not None:
                    break
                time.sleep(0.2)

            if proc.poll() is None:
                safe_name = ''.join(c if c.isalnum() or c in '._-' else '_' for c in name)
                remote_params = f'/tmp/roboracer_hil_params_{safe_name}.yaml'
                hil_session.upload_params(params_path, remote_params)
                print(f'[{name}] Startuję hil_jetson.launch.py na {hil_session.target}...')
                jetson_proc, jetson_thread = hil_session.start_nodes(
                    controller=controller,
                    path_source=path_source,
                    remote_params_path=remote_params,
                )

            deadline = time.time() + timeout_sec
            while True:
                if proc.poll() is not None:
                    break
                if jetson_proc is not None and jetson_proc.poll() is not None:
                    print(
                        f'[{name}] BŁĄD: proces na Jetsonie zakończył się przedwcześnie '
                        f'(kod={jetson_proc.returncode}) — zatrzymuję symulację na PC.'
                    )
                    stop_process_group(proc, name)
                    break
                if time.time() >= deadline:
                    print(f'[{name}] Timeout ({timeout_sec:.0f}s)')
                    stop_process_group(proc, name)
                    break
                time.sleep(0.5)
        else:
            try:
                proc.wait(timeout=timeout_sec)
            except subprocess.TimeoutExpired:
                print(f'[{name}] Timeout ({timeout_sec:.0f}s)')
                stop_process_group(proc, name)
    except KeyboardInterrupt:
        print(f'\n[{name}] Przerwano przez użytkownika')
        if hil_session is not None:
            hil_session.stop_nodes(jetson_proc, jetson_thread, name)
            jetson_proc = None
        stop_process_group(proc, name)
        cleanup_simulation(label=name)
        raise
    finally:
        if hil_session is not None and jetson_proc is not None:
            hil_session.stop_nodes(jetson_proc, jetson_thread, name)
        if proc.poll() is None:
            stop_process_group(proc, name)

    cleanup_simulation(label=name)


def print_summary(results_dir: Path):
    summary_path = results_dir / 'results.csv'
    if not summary_path.is_file():
        return
    with open(summary_path, newline='', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    if not rows:
        return

    rows.sort(
        key=lambda r: (
            r.get('finished') != '1',
            float(r.get('cte_rmse_m') or 1e9),
            float(r.get('lap_time_s') or 1e9),
        )
    )
    name_w = max(24, max(len(r.get('run_name', '')) for r in rows) + 2)
    print('\n================ PODSUMOWANIE ================')
    print(f"{'run_name':<{name_w}} {'ctrl':<13} {'status':<18} {'time[s]':>8} {'rmse[m]':>8} {'v_avg':>7}")
    print('-' * (name_w + 60))
    for r in rows:
        if r.get('finished') == '1':
            status = 'META'
        else:
            reason = (r.get('fail_reason') or '').strip()
            status = f'DNF({reason})' if reason else 'DNF'
        lap_t = float(r.get('lap_time_s') or 0.0)
        cte = float(r.get('cte_rmse_m') or 0.0)
        v_avg = float(r.get('v_avg_mps') or 0.0)
        print(
            f"{r.get('run_name', ''):<{name_w}} {r.get('controller', ''):<13} "
            f"{status:<18} {lap_t:8.2f} {cte:8.4f} {v_avg:7.2f}"
        )
    print(f'\nSzczegóły i wykresy: notebooks/experiment_dashboard.ipynb ({results_dir.name})')


def print_plan(
    experiments: list[dict],
    defaults: dict,
    results_dir: Path,
    hil_mode: bool = False,
    hil_ssh: str = '',
    hil_domain: int | None = None,
):
    track = 'easy' if defaults.get('easy', True) else 'hard'
    hil_str = (
        f' | hil=ssh({hil_ssh}), domain={hil_domain}'
        if hil_ssh
        else (f' | hil=manual, domain={hil_domain}' if hil_mode else '')
    )
    print(
        f'Plan: {len(experiments)} przejazdów | track={track} '
        f'| path_source={defaults.get("path_source", "camera")} '
        f'| rtf={defaults.get("rtf", 1.0)}{hil_str} | results_dir={results_dir}'
    )
    name_w = max(24, max(len(str(e['name'])) for e in experiments) + 2)
    print(f"{'run_name':<{name_w}} {'controller':<13} params")
    print('-' * (name_w + 48))
    for e in experiments:
        p_str = ', '.join(f'{k}={v}' for k, v in (e.get('params') or {}).items())
        print(f"{e['name']:<{name_w}} {e['controller']:<13} {p_str}")


def main(args=None):
    parser = argparse.ArgumentParser(
        description='Uruchom serię eksperymentów z pliku YAML (z obsługą --set / --grid / --resume).'
    )
    parser.add_argument(
        '--config',
        default=str(default_config_path()),
        help='Ścieżka do pliku YAML z definicjami eksperymentów',
    )
    parser.add_argument(
        '--controller',
        default='',
        help='Filtr regulatorów oddzielony przecinkami (np. stanley,pid)',
    )
    parser.add_argument(
        '--only',
        default='',
        help='Wzór/lista nazw eksperymentów (obsługuje globy, np. stanley_*,pp_cam_safe)',
    )
    parser.add_argument(
        '--set',
        action='append',
        default=[],
        help='Nadpisz parametr we wszystkich wybranych testach (np. --set k=1.4)',
    )
    parser.add_argument(
        '--grid',
        action='append',
        default=[],
        help='Siatka wartości parametru (np. --grid k=1.1,1.3 --grid speed_max=1.5,1.8)',
    )
    parser.add_argument(
        '--track',
        choices=['easy', 'hard'],
        default=None,
        help='Wybierz tor: easy (linefollower_track_easy) lub hard (linefollower_track)',
    )
    parser.add_argument(
        '--path-source',
        choices=['camera', 'gt'],
        default=None,
        help='Nadpisz źródło ścieżki (camera | gt)',
    )
    parser.add_argument(
        '--results-dir',
        default='',
        help='Katalog wyjściowy (domyślnie: ./experiment_results/<name lub timestamp>)',
    )
    parser.add_argument(
        '--name',
        default='',
        help='Nazwa serii w ./experiment_results/<name> (gdy brak --results-dir)',
    )
    parser.add_argument(
        '--resume',
        action='store_true',
        help='Pomiń przejazdy już ukończone (finished=1) w results.csv',
    )
    parser.add_argument(
        '--skip-existing',
        action='store_true',
        help='Pomiń wszystkie przejazdy obecne już w results.csv',
    )
    parser.add_argument('--gui', action='store_true', help='Pokaż okno Gazebo')
    parser.add_argument('--rviz', action='store_true', help='Uruchom RViz')
    parser.add_argument('--rtf', type=float, default=None, help='Nadpisz Gazebo RTF')
    parser.add_argument(
        '--stall-timeout',
        type=float,
        default=None,
        help='Nadpisz limit czasu symulacji bez postępu [s]',
    )
    parser.add_argument(
        '--max-sim-time',
        type=float,
        default=None,
        help='Nadpisz maksymalny czas symulacji okrążenia [s]',
    )
    parser.add_argument(
        '--hil',
        action='store_true',
        help='Tryb HIL (ręczny): PC uruchamia tylko symulację i ewaluację, percepcja i regulator na Jetsonie',
    )
    parser.add_argument(
        '--hil-ssh',
        default='',
        help='Tryb HIL automatyczny przez SSH do Jetsona (np. lsriw@192.168.1.50)',
    )
    parser.add_argument(
        '--hil-ws',
        default='~/PSRiA/AdamekLatoGlodKur',
        help='Ścieżka workspace\'a ROS 2 na Jetsonie (domyślnie: ~/PSRiA/AdamekLatoGlodKur)',
    )
    parser.add_argument(
        '--hil-domain',
        type=int,
        default=None,
        help='ROS_DOMAIN_ID dla PC i Jetsona (domyślnie bieżąca zmienna $ROS_DOMAIN_ID)',
    )
    parser.add_argument(
        '--hil-camera-topic',
        default='/camera/color/image_raw',
        help='Temat obrazu dla line_perception na Jetsonie',
    )
    parser.add_argument(
        '--hil-odom-topic',
        default='/odom_gt',
        help='Temat odometrii dla regulatora na Jetsonie',
    )
    parser.add_argument(
        '--hil-start-delay',
        type=float,
        default=3.0,
        help='Opóźnienie [s] po starcie Gazebo na PC przed uruchomieniem węzłów na Jetsonie (--hil-ssh)',
    )
    parser.add_argument(
        '--no-prompt',
        action='store_true',
        help='W ręcznym trybie --hil nie czekaj na Enter przed startem symulacji',
    )
    parser.add_argument(
        '--dry-run', '--list',
        dest='dry_run',
        action='store_true',
        help='Pokaż rozwiniętą listę eksperymentów i parametrów bez uruchamiania Gazebo',
    )
    parsed = parser.parse_args(args)

    hil_ssh = parsed.hil_ssh.strip()
    hil_mode = bool(parsed.hil or hil_ssh)
    if hil_mode:
        if parsed.hil_domain is not None:
            hil_domain = parsed.hil_domain
        else:
            raw_dom = os.environ.get('ROS_DOMAIN_ID', '0').strip() or '0'
            hil_domain = int(raw_dom)
    else:
        hil_domain = parsed.hil_domain

    cfg = yaml.safe_load(Path(parsed.config).read_text(encoding='utf-8')) or {}
    defaults = dict(cfg.get('defaults', {}))
    if parsed.track is not None:
        defaults['easy'] = parsed.track == 'easy'
    if parsed.path_source is not None:
        defaults['path_source'] = parsed.path_source
    if parsed.gui:
        defaults['gui'] = True
    if parsed.rviz:
        defaults['rviz'] = True
    if parsed.rtf is not None:
        defaults['rtf'] = parsed.rtf
    elif hil_mode:
        # W HIL sprzęt (Jetson) działa w czasie rzeczywistym — nie przyśpieszaj Gazebo do 5x.
        defaults['rtf'] = 1.0
    if parsed.stall_timeout is not None:
        defaults['stall_timeout'] = parsed.stall_timeout
    if parsed.max_sim_time is not None:
        defaults['max_sim_time'] = parsed.max_sim_time

    # 1) Rozwiń ewentualne `grid:` w YAML, 2) filtruj, 3) nałóż CLI `--set` / `--grid`.
    experiments = expand_experiments(list(cfg.get('experiments', [])))
    experiments = filter_experiments(
        experiments, controllers=parsed.controller, only=parsed.only
    )
    cli_set = parse_set_overrides(parsed.set)
    cli_grid = parse_grid_overrides(parsed.grid)
    if cli_set or cli_grid:
        experiments = expand_experiments(experiments, cli_set=cli_set, cli_grid=cli_grid)

    if parsed.results_dir:
        results_dir = Path(parsed.results_dir).resolve()
    else:
        batch_name = parsed.name.strip() or datetime.now().strftime('%Y%m%d_%H%M%S')
        results_dir = (default_results_root() / batch_name).resolve()

    if parsed.resume or parsed.skip_existing:
        existing = load_existing_statuses(results_dir)
        if parsed.skip_existing:
            experiments = [e for e in experiments if e['name'] not in existing]
        else:
            experiments = [e for e in experiments if not existing.get(e['name'], False)]

    if not experiments:
        raise SystemExit('Brak eksperymentów do uruchomienia.')

    if parsed.dry_run:
        print_plan(
            experiments,
            defaults,
            results_dir,
            hil_mode=hil_mode,
            hil_ssh=hil_ssh,
            hil_domain=hil_domain,
        )
        return

    if hil_mode and os.environ.get('ROS_LOCALHOST_ONLY') == '1':
        print('[HIL] UWAGA: ROS_LOCALHOST_ONLY=1 było ustawione — nadpisuję na komunikację w sieci (SUBNET).')

    hil_session = None
    if hil_ssh:
        hil_session = JetsonHilSession(
            target=hil_ssh,
            ws=parsed.hil_ws,
            domain_id=hil_domain,
            camera_topic=parsed.hil_camera_topic,
            odom_topic=parsed.hil_odom_topic,
        )
        hil_session.connect()

    results_dir.mkdir(parents=True, exist_ok=True)
    (results_dir / 'batch_config.yaml').write_text(
        yaml.safe_dump({'defaults': defaults, 'experiments': experiments}, sort_keys=False),
        encoding='utf-8',
    )

    print(f'Katalog wyników: {results_dir}')
    print(f'Liczba eksperymentów: {len(experiments)}')
    if hil_mode:
        print(
            f'Tryb HIL: {"SSH -> " + hil_ssh if hil_ssh else "ręczny"} '
            f'| ROS_DOMAIN_ID={hil_domain} | rtf={defaults.get("rtf", 1.0)}'
        )

    try:
        for exp in experiments:
            run_single(
                exp,
                defaults,
                results_dir,
                hil_mode=hil_mode,
                hil_session=hil_session,
                hil_domain=hil_domain,
                hil_ws=parsed.hil_ws,
                hil_camera_topic=parsed.hil_camera_topic,
                hil_odom_topic=parsed.hil_odom_topic,
                hil_start_delay=parsed.hil_start_delay,
                no_prompt=parsed.no_prompt,
            )
    except KeyboardInterrupt:
        print('\nPrzerwano serię — generuję podsumowanie z dotychczasowych wyników.')
    finally:
        if hil_session is not None:
            hil_session.close()

    print_summary(results_dir)


if __name__ == '__main__':
    main()
