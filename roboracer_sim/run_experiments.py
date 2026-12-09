#!/usr/bin/env python3
"""Automatyczny runner serii eksperymentów z config/experiments.yaml."""

import argparse
import csv
from datetime import datetime
import fnmatch
import itertools
import os
from pathlib import Path
import signal
import subprocess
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
    payload = {'/**': {'ros__parameters': params or {}}}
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
        # Nie zabijaj samego runnera.
        if 'run_experiments' in args:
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


def run_single(exp: dict, defaults: dict, results_dir: Path):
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

    cmd = [
        'ros2', 'launch', 'roboracer_sim', 'experiment.launch.py',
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
        f'max_sim_time:={max_sim_time}',
        f'stall_timeout:={stall_timeout}',
        f'start_timeout:={start_timeout}',
    ]

    print(f'\n=== [{name}] controller={controller}, path_source={path_source}, rtf={rtf} ===')
    print(' '.join(cmd))

    proc = subprocess.Popen(cmd, start_new_session=True)
    try:
        proc.wait(timeout=timeout_sec)
    except subprocess.TimeoutExpired:
        print(f'[{name}] Timeout ({timeout_sec:.0f}s)')
        stop_process_group(proc, name)
    except KeyboardInterrupt:
        print(f'\n[{name}] Przerwano przez użytkownika')
        stop_process_group(proc, name)
        cleanup_simulation(label=name)
        raise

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


def print_plan(experiments: list[dict], defaults: dict, results_dir: Path):
    track = 'easy' if defaults.get('easy', True) else 'hard'
    print(
        f'Plan: {len(experiments)} przejazdów | track={track} '
        f'| path_source={defaults.get("path_source", "camera")} '
        f'| rtf={defaults.get("rtf", 1.0)} | results_dir={results_dir}'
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
        '--dry-run', '--list',
        dest='dry_run',
        action='store_true',
        help='Pokaż rozwiniętą listę eksperymentów i parametrów bez uruchamiania Gazebo',
    )
    parsed = parser.parse_args(args)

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
        print_plan(experiments, defaults, results_dir)
        return

    results_dir.mkdir(parents=True, exist_ok=True)
    (results_dir / 'batch_config.yaml').write_text(
        yaml.safe_dump({'defaults': defaults, 'experiments': experiments}, sort_keys=False),
        encoding='utf-8',
    )

    print(f'Katalog wyników: {results_dir}')
    print(f'Liczba eksperymentów: {len(experiments)}')

    try:
        for exp in experiments:
            run_single(exp, defaults, results_dir)
    except KeyboardInterrupt:
        print('\nPrzerwano serię — generuję podsumowanie z dotychczasowych wyników.')

    print_summary(results_dir)


if __name__ == '__main__':
    main()
