#!/usr/bin/env python3
"""Runner serii eksperymentów z config/experiments.yaml (PC oraz HIL z Jetsonem)."""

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


PC_CLEANUP_PATTERNS = (
    'gz sim',
    'gz_tools_vendor/bin/gz',
    'experiment.launch.py',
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

# Klasy [x] zapobiegają temu, by pkill -f dopasował samą komendę pkill/ssh.
JETSON_PKILL_REGEX = '[l]ine_perception|[c]ontrol_stanley|[p]ure_pursuit|[r]oboracer_pid|role:=[j]etson'


def _remote_ws_expr(ws: str) -> str:
    ws = ws.strip()
    if ws == '~':
        return '"$HOME"'
    if ws.startswith('~/'):
        return f'"$HOME/"{shlex.quote(ws[2:])}'
    return shlex.quote(ws)


class JetsonSSH:
    """Jedno połączenie SSH (ControlMaster) z Jetsonem na całą serię HIL."""

    def __init__(self, target: str, ws: str, domain_id: int):
        self.target = target
        self.ws = ws
        self.domain_id = int(domain_id)
        self.sock = Path(f'/tmp/roboracer_hil_{os.getpid()}.sock')
        self.connected = False

    def _ssh(self) -> list[str]:
        return [
            'ssh', '-o', f'ControlPath={self.sock}', '-o', 'ControlMaster=no',
            '-o', 'ServerAliveInterval=15', self.target,
        ]

    def connect(self):
        self.sock.unlink(missing_ok=True)
        print(f'[HIL] Łączę SSH z {self.target}...')
        rc = subprocess.run([
            'ssh', '-M', '-S', str(self.sock), '-o', 'ControlPersist=no',
            '-o', 'ConnectTimeout=10', '-fN', self.target,
        ]).returncode
        if rc != 0:
            raise SystemExit(f'Nie udało się połączyć przez SSH z {self.target} (kod {rc}).')
        self.connected = True

        ws_expr = _remote_ws_expr(self.ws)
        check = subprocess.run(
            self._ssh() + [f'bash -c {shlex.quote(f"test -f {ws_expr}/install/setup.bash")}'],
            capture_output=True, text=True,
        )
        if check.returncode != 0:
            self.close()
            hint = ''
            local_home = str(Path.home()) + '/'
            if self.ws.startswith(local_home):
                hint = '\nWskazówka: bash na PC rozwinął ~ na lokalny $HOME — pomiń --jetson-ws albo użyj ścieżki na Jetsonie (np. /home/lsriw/...).'
            raise SystemExit(f'Brak {self.ws}/install/setup.bash na {self.target}.{hint}')
        print(f'[HIL] Połączono z {self.target} (ROS_DOMAIN_ID={self.domain_id})')

    def upload(self, local_path: Path, remote_path: str):
        subprocess.run(
            self._ssh() + [f'cat > {shlex.quote(remote_path)}'],
            input=local_path.read_bytes(), check=True,
        )

    def cleanup(self):
        if not self.connected:
            return
        cmd = (
            f'pkill -INT -f {shlex.quote(JETSON_PKILL_REGEX)} 2>/dev/null || true; '
            'sleep 1.5; '
            f'pkill -KILL -f {shlex.quote(JETSON_PKILL_REGEX)} 2>/dev/null || true'
        )
        subprocess.run(self._ssh() + [cmd], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def start(self, controller: str, path_source: str, remote_params: str):
        ws_expr = _remote_ws_expr(self.ws)
        remote_cmd = (
            f'export ROS_DOMAIN_ID={self.domain_id} ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET && '
            'unset ROS_LOCALHOST_ONLY && '
            f'source /opt/ros/jazzy/setup.bash && source {ws_expr}/install/setup.bash && '
            'exec ros2 launch roboracer_sim experiment.launch.py role:=jetson '
            f'controller:={shlex.quote(controller)} path_source:={shlex.quote(path_source)} '
            f'use_sim_time:=true params_file:={shlex.quote(remote_params)}'
        )
        proc = subprocess.Popen(
            self._ssh() + [f'bash -c {shlex.quote(remote_cmd)}'],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, bufsize=1, start_new_session=True,
        )
        def _stream():
            for line in proc.stdout:
                print(f'[JETSON] {line}', end='', flush=True)

        thread = threading.Thread(target=_stream, daemon=True)
        thread.start()
        return proc, thread

    def stop(self, proc, thread):
        self.cleanup()
        if proc is not None and proc.poll() is None:
            try:
                proc.wait(timeout=6.0)
            except subprocess.TimeoutExpired:
                stop_process_group(proc, 'JETSON', soft_timeout=2.0)
        if thread is not None:
            thread.join(timeout=1.5)

    def close(self):
        if self.connected:
            subprocess.run(
                ['ssh', '-S', str(self.sock), '-O', 'exit', self.target],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            )
            self.connected = False
        self.sock.unlink(missing_ok=True)


def default_config_path() -> Path:
    local_cfg = Path(__file__).resolve().parent.parent / 'config' / 'experiments.yaml'
    if local_cfg.is_file():
        return local_cfg
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('roboracer_sim')) / 'config' / 'experiments.yaml'


def default_results_root() -> Path:
    pkg_root = Path(__file__).resolve().parent.parent
    if (pkg_root / 'config' / 'experiments.yaml').is_file():
        return pkg_root / 'experiment_results'
    return Path.cwd() / 'experiment_results'


def write_ros_params_yaml(path: Path, params: dict):
    path.parent.mkdir(parents=True, exist_ok=True)
    normalized = {
        k: (float(v) if isinstance(v, int) and not isinstance(v, bool) else v)
        for k, v in (params or {}).items()
    }
    path.write_text(yaml.safe_dump({'/**': {'ros__parameters': normalized}}, sort_keys=False), encoding='utf-8')


def parse_overrides(items: list[str], is_grid: bool = False) -> dict:
    out = {}
    for item in items or []:
        if '=' not in item:
            flag = '--grid' if is_grid else '--set'
            raise SystemExit(f'Nieprawidłowy format {flag} "{item}" (oczekiwano KLUCZ=WARTOŚĆ)')
        key, raw = item.split('=', 1)
        if is_grid:
            vals = [yaml.safe_load(v.strip()) for v in raw.split(',') if v.strip()]
            if not vals:
                raise SystemExit(f'Pusta lista w --grid "{item}"')
            out[key.strip()] = vals
        else:
            out[key.strip()] = yaml.safe_load(raw.strip())
    return out


def _fmt_val(v) -> str:
    if isinstance(v, bool):
        return 'true' if v else 'false'
    if isinstance(v, float):
        return f'{v:g}'
    return str(v).replace(' ', '_').replace('/', '_')


def expand_experiments(experiments: list[dict], cli_set=None, cli_grid=None) -> list[dict]:
    cli_set, cli_grid = cli_set or {}, cli_grid or {}
    expanded, seen = [], {}

    def unique(base: str) -> str:
        seen[base] = seen.get(base, 0) + 1
        return base if seen[base] == 1 else f'{base}_{seen[base]}'

    for exp in experiments:
        base_params = {**(exp.get('params') or {}), **cli_set}
        grid = {**(exp.get('grid') or {}), **cli_grid}
        base_exp = {k: v for k, v in exp.items() if k not in ('params', 'grid')}
        if not grid:
            expanded.append({**base_exp, 'name': unique(str(exp['name'])), 'params': base_params})
            continue
        keys = list(grid.keys())
        seqs = [list(grid[k]) if isinstance(grid[k], (list, tuple)) else [grid[k]] for k in keys]
        for combo in itertools.product(*seqs):
            merged = {**base_params, **dict(zip(keys, combo))}
            suffix = '_'.join(f'{k}{_fmt_val(v)}' for k, v in zip(keys, combo))
            expanded.append({**base_exp, 'name': unique(f"{exp['name']}__{suffix}"), 'params': merged})
    return expanded


def filter_experiments(experiments: list[dict], controllers: str = '', only: str = '') -> list[dict]:
    result = list(experiments)
    if controllers:
        wanted = {c.strip() for c in controllers.split(',') if c.strip()}
        result = [e for e in result if e.get('controller') in wanted]
    if only:
        patterns = [p.strip() for p in only.split(',') if p.strip()]
        result = [e for e in result if any(fnmatch.fnmatchcase(str(e['name']), p) for p in patterns)]
    return result


def load_existing_statuses(results_dir: Path) -> dict[str, bool]:
    summary = results_dir / 'results.csv'
    if not summary.is_file():
        return {}
    with open(summary, newline='', encoding='utf-8') as f:
        return {r['run_name']: (r.get('finished') == '1') for r in csv.DictReader(f) if r.get('run_name')}


def _matching_pc_pids() -> list[int]:
    try:
        out = subprocess.check_output(['ps', '-eo', 'pid,args'], text=True)
    except Exception:
        return []
    pids = []
    for line in out.splitlines()[1:]:
        parts = line.strip().split(None, 1)
        if len(parts) < 2:
            continue
        pid_s, args = parts
        if 'run_experiments' in args or args.startswith('ssh ') or '/ssh ' in args:
            continue
        if any(pat in args for pat in PC_CLEANUP_PATTERNS):
            try:
                pids.append(int(pid_s))
            except ValueError:
                pass
    return pids


def cleanup_pc(label: str = '', wait_sec: float = 15.0):
    pids = _matching_pc_pids()
    if not pids:
        return
    for pid in pids:
        try:
            os.kill(pid, signal.SIGINT)
        except ProcessLookupError:
            pass
    deadline = time.time() + wait_sec
    while time.time() < deadline and _matching_pc_pids():
        time.sleep(0.4)
    for pid in _matching_pc_pids():
        try:
            os.kill(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    time.sleep(0.8)


def stop_process_group(proc, label: str, soft_timeout: float = 10.0):
    if proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, signal.SIGINT)
        proc.wait(timeout=soft_timeout)
        return
    except (ProcessLookupError, subprocess.TimeoutExpired):
        pass
    try:
        os.killpg(proc.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    proc.wait()


def run_single(
    exp: dict,
    defaults: dict,
    results_dir: Path,
    hil_mode: bool = False,
    jetson: JetsonSSH | None = None,
    domain_id: int | None = None,
    jetson_ws: str = '~/PSRiA/AdamekLatoGlodKur',
):
    name = str(exp['name'])
    controller = str(exp['controller'])
    easy = bool(exp.get('easy', defaults.get('easy', True)))
    path_source = str(exp.get('path_source', defaults.get('path_source', 'camera')))
    gui = bool(exp.get('gui', defaults.get('gui', False)))
    rviz = bool(exp.get('rviz', defaults.get('rviz', False)))
    rtf = float(exp.get('rtf', defaults.get('rtf', 1.0)))
    timeout_sec = float(exp.get('timeout_sec', defaults.get('timeout_sec', 180.0)))

    run_dir = results_dir / name
    params_path = run_dir / 'params.yaml'
    write_ros_params_yaml(params_path, exp.get('params', {}))
    (run_dir / 'trajectory.csv').unlink(missing_ok=True)

    cleanup_pc(name)
    if jetson is not None:
        jetson.cleanup()

    role = 'sim' if hil_mode else 'all'
    cmd = [
        'ros2', 'launch', 'roboracer_sim', 'experiment.launch.py',
        f'role:={role}',
        f'controller:={controller}',
        f'easy:={"true" if easy else "false"}',
        f'path_source:={path_source}',
        f'gui:={"true" if gui else "false"}',
        f'rviz:={"true" if rviz else "false"}',
        f'rtf:={rtf}',
        f'params_file:={params_path}',
        f'run_name:={name}',
        f'results_dir:={results_dir}',
        'exit_on_finish:=true',
        f'max_sim_time:={float(exp.get("max_sim_time", defaults.get("max_sim_time", 300.0)))}',
        f'stall_timeout:={float(exp.get("stall_timeout", defaults.get("stall_timeout", 15.0)))}',
        f'start_timeout:={float(exp.get("start_timeout", defaults.get("start_timeout", 30.0)))}',
    ]

    mode_str = f'HIL/SSH({jetson.target})' if jetson else ('HIL/manual' if hil_mode else 'PC')
    print(f'\n=== [{name}] {mode_str} | controller={controller} | path_source={path_source} | rtf={rtf} ===')

    if hil_mode and jetson is None:
        dom = domain_id if domain_id is not None else int(os.environ.get('ROS_DOMAIN_ID', '0'))
        base = name.split('__', 1)[0]
        print(
            f'\nUruchom na Jetsonie:\n'
            f'  cd {jetson_ws} && export ROS_DOMAIN_ID={dom} && '
            f'source /opt/ros/jazzy/setup.bash && source install/setup.bash\n'
            f'  ros2 launch roboracer_sim experiment.launch.py role:=jetson '
            f'experiment:={base} path_source:={path_source}\n'
        )
        input('>>> Wciśnij Enter po uruchomieniu Jetsona (Ctrl+C = przerwij)... ')

    env = None
    if hil_mode or domain_id is not None:
        env = os.environ.copy()
        if domain_id is not None:
            env['ROS_DOMAIN_ID'] = str(domain_id)
        env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'SUBNET'
        env.pop('ROS_LOCALHOST_ONLY', None)

    pc_proc = subprocess.Popen(cmd, env=env, start_new_session=True)
    j_proc, j_thread = None, None

    try:
        if jetson is not None:
            # Chwila na start Gazebo/mostka, zanim Jetson zacznie publikować.
            for _ in range(15):
                if pc_proc.poll() is not None:
                    break
                time.sleep(0.2)
            if pc_proc.poll() is None:
                remote_params = f'/tmp/roboracer_hil_params_{os.getpid()}.yaml'
                jetson.upload(params_path, remote_params)
                j_proc, j_thread = jetson.start(controller, path_source, remote_params)

        deadline = time.time() + timeout_sec
        while pc_proc.poll() is None:
            if j_proc is not None and j_proc.poll() is not None:
                print(f'[{name}] BŁĄD: Jetson zakończył pracę przedwcześnie (kod {j_proc.returncode}).')
                stop_process_group(pc_proc, name)
                break
            if time.time() >= deadline:
                print(f'[{name}] Timeout ({timeout_sec:.0f}s)')
                stop_process_group(pc_proc, name)
                break
            time.sleep(0.5)
    except KeyboardInterrupt:
        print(f'\n[{name}] Przerwano')
        raise
    finally:
        if jetson is not None and j_proc is not None:
            jetson.stop(j_proc, j_thread)
        stop_process_group(pc_proc, name)
        cleanup_pc(name)


def print_summary(results_dir: Path):
    summary = results_dir / 'results.csv'
    if not summary.is_file():
        return
    with open(summary, newline='', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    if not rows:
        return
    rows.sort(key=lambda r: (
        r.get('finished') != '1',
        float(r.get('cte_rmse_m') or 1e9),
        float(r.get('lap_time_s') or 1e9),
    ))
    w = max(24, max(len(r.get('run_name', '')) for r in rows) + 2)
    print('\n================ PODSUMOWANIE ================')
    print(f"{'run_name':<{w}} {'ctrl':<13} {'status':<18} {'time[s]':>8} {'rmse[m]':>8} {'v_avg':>7}")
    print('-' * (w + 60))
    for r in rows:
        status = 'META' if r.get('finished') == '1' else (
            f"DNF({r['fail_reason']})" if (r.get('fail_reason') or '').strip() else 'DNF'
        )
        print(
            f"{r.get('run_name', ''):<{w}} {r.get('controller', ''):<13} {status:<18} "
            f"{float(r.get('lap_time_s') or 0):8.2f} {float(r.get('cte_rmse_m') or 0):8.4f} "
            f"{float(r.get('v_avg_mps') or 0):7.2f}"
        )
    print(f'\nSzczegóły i wykresy: notebooks/experiment_dashboard.ipynb ({results_dir.name})')


def main(args=None):
    parser = argparse.ArgumentParser(description='Seria eksperymentów z experiments.yaml (PC oraz HIL).')
    parser.add_argument('--config', default=str(default_config_path()))
    parser.add_argument('--controller', default='', help='Filtr regulatorów (np. stanley,pid)')
    parser.add_argument('--only', default='', help='Filtr nazw/globów (np. stanley_*,pp_cam_safe)')
    parser.add_argument('--set', action='append', default=[], help='Nadpisz parametr (KLUCZ=WARTOŚĆ)')
    parser.add_argument('--grid', action='append', default=[], help='Siatka parametru (KLUCZ=W1,W2)')
    parser.add_argument('--track', choices=['easy', 'hard'], default=None)
    parser.add_argument('--path-source', choices=['camera', 'gt'], default=None)
    parser.add_argument('--results-dir', default='')
    parser.add_argument('--name', default='')
    parser.add_argument('--resume', action='store_true')
    parser.add_argument('--skip-existing', action='store_true')
    parser.add_argument('--gui', action='store_true')
    parser.add_argument('--rviz', action='store_true')
    parser.add_argument('--rtf', type=float, default=None)
    parser.add_argument('--stall-timeout', type=float, default=None)
    parser.add_argument('--max-sim-time', type=float, default=None)
    parser.add_argument('--hil', action='store_true', help='HIL ręczny (PC=symulacja, Jetson=ręcznie)')
    parser.add_argument('--jetson', '--hil-ssh', dest='jetson', default='', help='HIL automatyczny SSH (np. lsriw@192.168.50.38)')
    parser.add_argument('--jetson-ws', '--hil-ws', dest='jetson_ws', default='~/PSRiA/AdamekLatoGlodKur')
    parser.add_argument('--domain', '--hil-domain', dest='domain', type=int, default=None)
    parser.add_argument('--dry-run', '--list', dest='dry_run', action='store_true')
    p = parser.parse_args(args)

    hil_mode = bool(p.hil or p.jetson.strip())
    domain_id = p.domain if p.domain is not None else (int(os.environ.get('ROS_DOMAIN_ID', '0') or '0') if hil_mode else None)

    cfg = yaml.safe_load(Path(p.config).read_text(encoding='utf-8')) or {}
    defaults = dict(cfg.get('defaults', {}))
    if p.track is not None:
        defaults['easy'] = p.track == 'easy'
    if p.path_source is not None:
        defaults['path_source'] = p.path_source
    if p.gui:
        defaults['gui'] = True
    if p.rviz:
        defaults['rviz'] = True
    if p.rtf is not None:
        defaults['rtf'] = p.rtf
    elif hil_mode:
        defaults['rtf'] = 1.0
    if p.stall_timeout is not None:
        defaults['stall_timeout'] = p.stall_timeout
    if p.max_sim_time is not None:
        defaults['max_sim_time'] = p.max_sim_time

    experiments = filter_experiments(expand_experiments(list(cfg.get('experiments', []))), p.controller, p.only)
    cli_set, cli_grid = parse_overrides(p.set), parse_overrides(p.grid, is_grid=True)
    if cli_set or cli_grid:
        experiments = expand_experiments(experiments, cli_set, cli_grid)

    results_dir = (
        Path(p.results_dir).resolve()
        if p.results_dir
        else (default_results_root() / (p.name.strip() or datetime.now().strftime('%Y%m%d_%H%M%S'))).resolve()
    )
    if p.resume or p.skip_existing:
        existing = load_existing_statuses(results_dir)
        experiments = [e for e in experiments if (e['name'] not in existing if p.skip_existing else not existing.get(e['name'], False))]
    if not experiments:
        raise SystemExit('Brak eksperymentów do uruchomienia.')

    if p.dry_run:
        hil_info = f' | jetson={p.jetson}, domain={domain_id}' if p.jetson else (f' | hil=manual, domain={domain_id}' if hil_mode else '')
        print(f'Plan: {len(experiments)} przejazdów | track={"easy" if defaults.get("easy", True) else "hard"} | rtf={defaults.get("rtf", 1.0)}{hil_info} | {results_dir}')
        for e in experiments:
            params_s = ', '.join(f'{k}={v}' for k, v in (e.get('params') or {}).items())
            print(f"  {e['name']:<28} {e['controller']:<13} {params_s}")
        return

    jetson = JetsonSSH(p.jetson.strip(), p.jetson_ws, domain_id) if p.jetson.strip() else None
    if jetson is not None:
        jetson.connect()

    results_dir.mkdir(parents=True, exist_ok=True)
    (results_dir / 'batch_config.yaml').write_text(
        yaml.safe_dump({'defaults': defaults, 'experiments': experiments}, sort_keys=False), encoding='utf-8'
    )

    try:
        for exp in experiments:
            run_single(exp, defaults, results_dir, hil_mode=hil_mode, jetson=jetson, domain_id=domain_id, jetson_ws=p.jetson_ws)
    except KeyboardInterrupt:
        print('\nPrzerwano serię — generuję podsumowanie.')
    finally:
        if jetson is not None:
            jetson.close()

    print_summary(results_dir)


if __name__ == '__main__':
    main()
