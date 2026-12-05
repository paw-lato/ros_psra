from dataclasses import dataclass
import json
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Union

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import yaml
from IPython.display import HTML, display

PALETTE = [
    "#1f77b4", "#2ca02c", "#d62728", "#9467bd", "#ff7f0e",
    "#17becf", "#e377c2", "#8c564b", "#bcbd22", "#393b79",
    "#637939", "#8c6d31", "#843c39", "#7b4173", "#3182bd",
]

PLOT_STYLE = {
    "figure.facecolor": "white",
    "axes.facecolor": "white",
    "axes.edgecolor": "#cccccc",
    "axes.labelcolor": "#222222",
    "axes.titlecolor": "#111111",
    "xtick.color": "#444444",
    "ytick.color": "#444444",
    "grid.color": "#e5e5e5",
    "text.color": "#222222",
    "legend.facecolor": "white",
    "legend.edgecolor": "#cccccc",
    "font.size": 10,
}

NUMERIC_COLS = [
    "lap_time_s", "cte_rmse_m", "cte_mean_m", "cte_max_m", "cte_min_m",
    "v_mean_mps", "v_max_mps", "v_avg_mps", "distance_m", "progress_m", "gt_length_m",
]


@dataclass
class DashboardData:
    root: Path
    results_roots: List[Path]
    batches: List[Path]
    selected_batches: List[Path]
    batch_label: str
    multi_batch: bool
    summary: pd.DataFrame
    view: pd.DataFrame
    params: Dict[str, dict]
    params_df: pd.DataFrame
    trajs: Dict[str, pd.DataFrame]
    gt: pd.DataFrame
    colors: Dict[str, str]
    score_time_weight: float


def apply_plot_style() -> None:
    plt.rcParams.update(PLOT_STYLE)


def repo_root(start: Optional[Path] = None) -> Path:
    anchors = [start.resolve()] if start is not None else [Path.cwd().resolve(), Path(__file__).resolve().parent]
    for anchor in anchors:
        for candidate in (anchor, *anchor.parents):
            if (candidate / "config" / "experiments.yaml").is_file() and (candidate / "roboracer_sim").is_dir():
                return candidate
    raise FileNotFoundError("Otwórz notebook z katalogu roboracer_sim albo notebooks/")


def get_results_roots(root: Path) -> List[Path]:
    roots: List[Path] = []
    seen = set()
    for cand in (root / "experiment_results", root.parent / "experiment_results"):
        if cand.is_dir():
            resolved = cand.resolve()
            if resolved not in seen:
                seen.add(resolved)
                roots.append(cand)
    return roots


def list_batches(results_roots: Optional[Sequence[Path]] = None) -> List[Path]:
    if results_roots is None:
        results_roots = get_results_roots(repo_root())
    seen = set()
    found: List[Path] = []
    for root in results_roots:
        if not root.is_dir():
            continue
        for p in root.iterdir():
            if p.is_dir() and (p / "results.csv").is_file():
                rp = p.resolve()
                if rp not in seen:
                    seen.add(rp)
                    found.append(p)
    return sorted(found, key=lambda p: (p / "results.csv").stat().st_mtime)


def load_params(path: Path) -> dict:
    if not path.is_file():
        return {}
    data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    node = next(iter(data.values()), {}) if isinstance(data, dict) else {}
    return dict((node or {}).get("ros__parameters", {}) or {})


def _normalize_summary(df: pd.DataFrame, time_weight: float = 0.5) -> pd.DataFrame:
    out = df.copy()
    out["finished"] = out["finished"].astype(int).astype(bool)
    if "fail_reason" not in out.columns:
        out["fail_reason"] = ""
    else:
        out["fail_reason"] = out["fail_reason"].astype("object").fillna("").astype(str)

    for col in NUMERIC_COLS:
        if col in out.columns:
            out[col] = pd.to_numeric(out[col], errors="coerce")

    if "progress_m" in out.columns and "gt_length_m" in out.columns:
        out["completion_pct"] = np.where(
            out["finished"],
            100.0,
            np.clip(100.0 * out["progress_m"] / out["gt_length_m"].replace(0, np.nan), 0, 99.9),
        )
    else:
        out["completion_pct"] = np.where(out["finished"], 100.0, np.nan)

    done_mask = out["finished"]
    out["score"] = float("inf")
    if done_mask.any():
        min_t = max(float(out.loc[done_mask, "lap_time_s"].min()), 1e-9)
        min_rmse = max(float(out.loc[done_mask, "cte_rmse_m"].min()), 1e-9)
        w = float(np.clip(time_weight, 0.0, 1.0))
        out.loc[done_mask, "score"] = (
            w * (out.loc[done_mask, "lap_time_s"] / min_t)
            + (1.0 - w) * (out.loc[done_mask, "cte_rmse_m"] / min_rmse)
        )
    return out.sort_values(["finished", "score", "completion_pct"], ascending=[False, True, False]).reset_index(drop=True)


def load_summary(path: Path, time_weight: float = 0.5) -> pd.DataFrame:
    return _normalize_summary(pd.read_csv(path), time_weight=time_weight)


def load_trajectory(path: Path, max_points: int = 1800) -> pd.DataFrame:
    columns = ["t", "x", "y", "speed", "cte"]
    if not path.is_file():
        return pd.DataFrame(columns=columns)
    traj = pd.read_csv(path)
    if len(traj) > max_points:
        step = max(1, len(traj) // max_points)
        traj = pd.concat([traj.iloc[::step], traj.iloc[[-1]]], ignore_index=True).drop_duplicates()
    return traj


def load_dashboard_data(
    batch: Union[str, Sequence[str]] = "",
    controllers: Sequence[str] = (),
    finished_only: bool = False,
    score_time_weight: float = 0.5,
    display_batches: bool = True,
) -> DashboardData:
    apply_plot_style()
    root = repo_root()
    results_roots = get_results_roots(root)
    batches = list_batches(results_roots)
    if not batches:
        raise FileNotFoundError(f"Brak results.csv w {[str(r) for r in results_roots]}")

    batch_lookup = {bp.name: bp for bp in batches}
    if display_batches:
        batch_rows = []
        for bp in batches:
            bdf = load_summary(bp / "results.csv", score_time_weight)
            bdone = bdf[bdf["finished"]]
            try:
                loc = str(bp.parent.relative_to(root.parent))
            except ValueError:
                loc = str(bp.parent)
            batch_rows.append({
                "batch": bp.name,
                "location": loc,
                "runs": len(bdf),
                "finished": int(bdone.shape[0]),
                "best_run": str(bdone.iloc[0]["run_name"]) if len(bdone) else "—",
                "best_rmse_m": round(float(bdone["cte_rmse_m"].min()), 4) if len(bdone) else np.nan,
                "fastest_s": round(float(bdone["lap_time_s"].min()), 2) if len(bdone) else np.nan,
            })
        display(pd.DataFrame(batch_rows))

    if isinstance(batch, (list, tuple)):
        batch_names = [str(b) for b in batch if str(b).strip()]
    elif str(batch).strip():
        batch_names = [str(batch).strip()]
    else:
        batch_names = [batches[-1].name]
    if not batch_names:
        batch_names = [batches[-1].name]

    results_root = root / "experiment_results"
    selected_batches: List[Path] = []
    for name in batch_names:
        explicit = Path(name)
        if explicit.is_dir() and (explicit / "results.csv").is_file():
            selected_batches.append(explicit)
        elif name in batch_lookup:
            selected_batches.append(batch_lookup[name])
        else:
            selected_batches.append(results_root / name)

    for bdir in selected_batches:
        if not (bdir / "results.csv").is_file():
            raise FileNotFoundError(f"Brak wyników: {bdir}")

    multi_batch = len(selected_batches) > 1
    parts = []
    params: Dict[str, dict] = {}
    trajs: Dict[str, pd.DataFrame] = {}

    for bdir in selected_batches:
        raw_df = pd.read_csv(bdir / "results.csv")
        raw_df["batch"] = bdir.name
        for orig_name in raw_df["run_name"].astype(str):
            key = f"{bdir.name}/{orig_name}" if multi_batch else orig_name
            run_dir = bdir / orig_name
            params[key] = load_params(run_dir / "params.yaml")
            trajs[key] = load_trajectory(run_dir / "trajectory.csv")
        if multi_batch:
            raw_df["run_name"] = raw_df["run_name"].astype(str).map(lambda n, b=bdir.name: f"{b}/{n}")
        parts.append(raw_df)

    summary = _normalize_summary(pd.concat(parts, ignore_index=True), time_weight=score_time_weight)
    params_df = pd.DataFrame.from_dict(params, orient="index")
    params_df.index.name = "run_name"

    view = summary.copy()
    if controllers:
        view = view[view["controller"].isin(list(controllers))]
    if finished_only:
        view = view[view["finished"]]
    view = view.reset_index(drop=True)

    gt = pd.DataFrame(columns=["x", "y"])
    if len(summary):
        track = str(summary.iloc[0]["track"])
        gt_file = root / "worlds" / track / "line_gt.csv"
        if gt_file.is_file():
            raw = pd.read_csv(gt_file)
            gt = pd.DataFrame({"x": raw["X"] / 1000.0, "y": raw["Y"] / 1000.0})

    colors = {row.run_name: PALETTE[i % len(PALETTE)] for i, row in view.iterrows()}
    batch_label = ", ".join(bdir.name for bdir in selected_batches)
    print(f"Batch: {batch_label} | Tor: {summary.iloc[0]['track'] if len(summary) else '?'} | Widok: {len(view)}/{len(summary)} przejazdów")

    return DashboardData(
        root=root,
        results_roots=results_roots,
        batches=batches,
        selected_batches=selected_batches,
        batch_label=batch_label,
        multi_batch=multi_batch,
        summary=summary,
        view=view,
        params=params,
        params_df=params_df,
        trajs=trajs,
        gt=gt,
        colors=colors,
        score_time_weight=score_time_weight,
    )


def _format_status(r) -> str:
    if r["finished"]:
        return "✅ META"
    reason = str(r.get("fail_reason", "")).strip()
    if reason:
        return f"❌ DNF: {reason} ({r['completion_pct']:.0f}%)"
    return f"❌ DNF ({r['completion_pct']:.0f}%)"


def show_summary(data: DashboardData) -> None:
    view = data.view
    done = view[view["finished"]]
    finish_rate = (100.0 * len(done) / len(view)) if len(view) else 0.0

    if len(done):
        best = done.sort_values("score").iloc[0]
        fastest = done.sort_values("lap_time_s").iloc[0]
        accurate = done.sort_values("cte_rmse_m").iloc[0]
        cards_html = f"""
        <div style="display:grid; grid-template-columns:repeat(4, minmax(180px, 1fr)); gap:12px; margin:10px 0 18px 0; font-family:system-ui,-apple-system,sans-serif;">
          <div style="background:#ffffff; border:1px solid #d9d9d9; border-left:4px solid #2ca02c; border-radius:8px; padding:12px 14px;">
            <div style="color:#555555; font-size:11px; text-transform:uppercase; letter-spacing:0.6px;">🏆 Best Overall (Score)</div>
            <div style="color:#111111; font-size:17px; font-weight:700; margin-top:4px;">{best['run_name']}</div>
            <div style="color:#2ca02c; font-size:13px; margin-top:2px;">score: <b>{best['score']:.3f}</b> ({best['controller']})</div>
          </div>
          <div style="background:#ffffff; border:1px solid #d9d9d9; border-left:4px solid #1f77b4; border-radius:8px; padding:12px 14px;">
            <div style="color:#555555; font-size:11px; text-transform:uppercase; letter-spacing:0.6px;">⚡ Najszybsze okrążenie</div>
            <div style="color:#111111; font-size:17px; font-weight:700; margin-top:4px;">{fastest['run_name']}</div>
            <div style="color:#1f77b4; font-size:13px; margin-top:2px;"><b>{fastest['lap_time_s']:.2f} s</b> (v̄={fastest['v_avg_mps']:.2f} m/s)</div>
          </div>
          <div style="background:#ffffff; border:1px solid #d9d9d9; border-left:4px solid #7b4173; border-radius:8px; padding:12px 14px;">
            <div style="color:#555555; font-size:11px; text-transform:uppercase; letter-spacing:0.6px;">🎯 Najniższy błąd (RMSE)</div>
            <div style="color:#111111; font-size:17px; font-weight:700; margin-top:4px;">{accurate['run_name']}</div>
            <div style="color:#7b4173; font-size:13px; margin-top:2px;"><b>{accurate['cte_rmse_m']:.4f} m</b> (max={accurate['cte_max_m']:.3f} m)</div>
          </div>
          <div style="background:#ffffff; border:1px solid #d9d9d9; border-left:4px solid #e67e22; border-radius:8px; padding:12px 14px;">
            <div style="color:#555555; font-size:11px; text-transform:uppercase; letter-spacing:0.6px;">🏁 Ukończone przejazdy</div>
            <div style="color:#111111; font-size:17px; font-weight:700; margin-top:4px;">{len(done)} / {len(view)} ({finish_rate:.0f}%)</div>
            <div style="color:#555555; font-size:13px; margin-top:2px;">Batch: {data.batch_label}</div>
          </div>
        </div>
        """
    else:
        cards_html = "<div style='padding:12px; background:#fff5f5; border:1px solid #f5c2c2; border-radius:8px; color:#b42318;'>⚠️ Brak ukończonych przejazdów w wybranym filtrze.</div>"

    display(HTML(cards_html))

    table = view.copy()
    table["status"] = table.apply(_format_status, axis=1)
    table["score_val"] = table["score"].map(lambda v: np.nan if v == float("inf") else float(v))
    table["params"] = table["run_name"].map(
        lambda name: ", ".join(f"{k}={v}" for k, v in data.params.get(name, {}).items())
    )

    cols = [
        *(["batch"] if data.multi_batch else []),
        "run_name", "controller", "path_source", "status",
        "lap_time_s", "cte_rmse_m", "cte_max_m", "v_avg_mps", "v_max_mps", "score_val", "params",
    ]
    cols = [c for c in cols if c in table.columns]

    styled = (
        table[cols]
        .rename(columns={"score_val": "score"})
        .style
        .format({
            "lap_time_s": "{:.2f} s",
            "cte_rmse_m": "{:.4f} m",
            "cte_max_m": "{:.3f} m",
            "v_avg_mps": "{:.2f} m/s",
            "v_max_mps": "{:.2f} m/s",
            "score": lambda x: "—" if pd.isna(x) else f"{x:.3f}",
        })
        .background_gradient(subset=["score"], cmap="RdYlGn_r")
        .bar(subset=["cte_rmse_m"], color="#1f77b433")
        .set_properties(**{"text-align": "left", "font-size": "12px"})
        .set_table_styles([
            {"selector": "", "props": [("background-color", "#ffffff"), ("color", "#111111"), ("border-collapse", "collapse")]},
            {"selector": "thead th", "props": [("background-color", "#ffffff"), ("color", "#111111"), ("border-bottom", "2px solid #cccccc")]},
            {"selector": "th.row_heading", "props": [("background-color", "#ffffff"), ("color", "#555555"), ("border-bottom", "1px solid #e5e5e5")]},
            {"selector": "tbody tr", "props": [("background-color", "#ffffff"), ("color", "#111111")]},
            {"selector": "tbody tr:nth-child(odd)", "props": [("background-color", "#ffffff")]},
            {"selector": "tbody tr:nth-child(even)", "props": [("background-color", "#ffffff")]},
            {"selector": "td", "props": [("border-bottom", "1px solid #e5e5e5")]},
        ])
    )
    display(styled)


def build_replay_player(
    view_df: pd.DataFrame,
    trajs_dict: dict,
    gt_df: pd.DataFrame,
    color_map: dict,
    max_runs: int = 8,
) -> HTML:
    replay_df = view_df.head(max_runs)
    runs_payload = []
    max_t = 0.0
    all_x, all_y = [], []
    max_speed, max_cte = 1.0, 0.1

    if len(gt_df):
        all_x.extend(gt_df["x"].tolist())
        all_y.extend(gt_df["y"].tolist())

    for row in replay_df.itertuples(index=False):
        tr = trajs_dict.get(row.run_name)
        if tr is None or tr.empty:
            continue
        step = max(1, len(tr) // 600)
        sub = pd.concat([tr.iloc[::step], tr.iloc[[-1]]], ignore_index=True).drop_duplicates()
        t_arr = np.round(sub["t"].to_numpy(dtype=float), 3).tolist()
        x_arr = np.round(sub["x"].to_numpy(dtype=float), 3).tolist()
        y_arr = np.round(sub["y"].to_numpy(dtype=float), 3).tolist()
        v_arr = np.round(sub["speed"].to_numpy(dtype=float), 2).tolist() if "speed" in sub else [0.0] * len(t_arr)
        c_arr = np.round(sub["cte"].abs().to_numpy(dtype=float), 3).tolist() if "cte" in sub else [0.0] * len(t_arr)

        if t_arr:
            max_t = max(max_t, t_arr[-1])
        all_x.extend(x_arr)
        all_y.extend(y_arr)
        if v_arr:
            max_speed = max(max_speed, max(v_arr))
        if c_arr:
            max_cte = max(max_cte, np.percentile(c_arr, 95) if len(c_arr) > 5 else max(c_arr))

        runs_payload.append({
            "name": str(row.run_name),
            "controller": str(row.controller),
            "finished": bool(row.finished),
            "color": color_map.get(row.run_name, "#1f77b4"),
            "t": t_arr,
            "x": x_arr,
            "y": y_arr,
            "v": v_arr,
            "cte": c_arr,
            "visible": True,
        })

    if not runs_payload or not all_x:
        return HTML("<div style='color:#555555; padding:12px;'>Brak danych trajektorii (trajectory.csv) do odtworzenia.</div>")

    payload = {
        "gt_x": np.round(gt_df["x"].to_numpy(dtype=float), 3).tolist() if len(gt_df) else [],
        "gt_y": np.round(gt_df["y"].to_numpy(dtype=float), 3).tolist() if len(gt_df) else [],
        "runs": runs_payload,
        "max_t": round(max_t, 3),
        "bounds": {
            "min_x": float(min(all_x)),
            "max_x": float(max(all_x)),
            "min_y": float(min(all_y)),
            "max_y": float(max(all_y)),
        },
        "max_speed": round(float(max_speed), 2),
        "max_cte": round(float(max(max_cte, 0.05)), 3),
    }

    uid = f"rr_player_{np.random.randint(100000, 999999)}"
    data_json = json.dumps(payload)

    html = f"""
    <div id="{uid}" style="background:#ffffff; border:1px solid #d0d0d0; border-radius:10px; padding:14px; font-family:system-ui,-apple-system,sans-serif; color:#222222; max-width:1150px;">
      <!-- Controls bar -->
      <div style="display:flex; flex-wrap:wrap; align-items:center; gap:10px; margin-bottom:12px; background:#f8f8f8; padding:10px 12px; border-radius:8px; border:1px solid #e5e5e5;">
        <button id="{uid}_play" style="background:#238636; color:#fff; border:none; border-radius:6px; padding:6px 14px; font-weight:600; cursor:pointer; min-width:86px;">▶ Start</button>
        <button id="{uid}_reset" style="background:#f2f2f2; color:#222222; border:1px solid #d0d0d0; border-radius:6px; padding:6px 10px; cursor:pointer;">⏮ 0s</button>
        <input id="{uid}_slider" type="range" min="0" max="{payload['max_t']}" step="0.02" value="0" style="flex:1; min-width:180px; accent-color:#1f77b4; cursor:pointer;">
        <span id="{uid}_time" style="font-family:monospace; font-size:13px; color:#111111; min-width:115px; text-align:right;">0.00 / {payload['max_t']:.2f} s</span>
        <select id="{uid}_speed" style="background:#ffffff; color:#222222; border:1px solid #d0d0d0; border-radius:6px; padding:5px 8px; cursor:pointer;">
          <option value="0.5">0.5x</option>
          <option value="1" selected>1.0x</option>
          <option value="2">2.0x</option>
          <option value="4">4.0x</option>
        </select>
        <select id="{uid}_mode" style="background:#ffffff; color:#222222; border:1px solid #d0d0d0; border-radius:6px; padding:5px 8px; cursor:pointer;">
          <option value="run" selected>Kolor: Przejazd</option>
          <option value="speed">Kolor: Prędkość (m/s)</option>
          <option value="cte">Kolor: Błąd CTE (m)</option>
        </select>
      </div>

      <!-- Main viewport + Live Telemetry Sidebar -->
      <div style="display:grid; grid-template-columns: 1.65fr 1fr; gap:14px; align-items:start;">
        <div style="position:relative; background:#f8f8f8; border:1px solid #e5e5e5; border-radius:8px; overflow:hidden;">
          <canvas id="{uid}_canvas" width="680" height="500" style="width:100%; height:auto; display:block;"></canvas>
          <div id="{uid}_legend_bar" style="position:absolute; bottom:10px; left:12px; font-size:11px; color:#555555; background:rgba(255,255,255,0.92); padding:4px 8px; border-radius:4px; border:1px solid #d0d0d0;">
            Linia przerywana: Ground Truth | ● Pozycja aktualna | ✕ Koniec DNF
          </div>
        </div>

        <div style="background:#f8f8f8; border:1px solid #e5e5e5; border-radius:8px; padding:10px; max-height:500px; overflow-y:auto;">
          <div style="font-size:11px; text-transform:uppercase; letter-spacing:0.6px; color:#555555; margin-bottom:8px; display:flex; justify-content:space-between;">
            <span>Telemetria Live (kliknij aby ukryć)</span>
            <span>v | CTE</span>
          </div>
          <div id="{uid}_hud" style="display:flex; flex-direction:column; gap:6px;"></div>
        </div>
      </div>
    </div>

    <script>
    (function() {{
      const DATA = {data_json};
      const canvas = document.getElementById("{uid}_canvas");
      const ctx = canvas.getContext("2d");
      const playBtn = document.getElementById("{uid}_play");
      const resetBtn = document.getElementById("{uid}_reset");
      const slider = document.getElementById("{uid}_slider");
      const timeLabel = document.getElementById("{uid}_time");
      const speedSel = document.getElementById("{uid}_speed");
      const modeSel = document.getElementById("{uid}_mode");
      const hud = document.getElementById("{uid}_hud");
      const legendBar = document.getElementById("{uid}_legend_bar");

      let currentTime = 0;
      let playing = false;
      let lastFrameTs = null;

      // Coordinate transform preserving aspect ratio
      const pad = 36;
      const spanX = Math.max(DATA.bounds.max_x - DATA.bounds.min_x, 1e-3);
      const spanY = Math.max(DATA.bounds.max_y - DATA.bounds.min_y, 1e-3);
      const scale = Math.min((canvas.width - 2 * pad) / spanX, (canvas.height - 2 * pad) / spanY);
      const offsetX = (canvas.width - spanX * scale) / 2 - DATA.bounds.min_x * scale;
      const offsetY = (canvas.height + spanY * scale) / 2 + DATA.bounds.min_y * scale;

      const toPxX = (x) => x * scale + offsetX;
      const toPxY = (y) => -y * scale + offsetY;

      function heatColor(ratio, invert=false) {{
        let r = Math.max(0, Math.min(1, ratio));
        if (invert) r = 1 - r;
        const hue = r * 120; // 0=red, 120=green
        return `hsl(${{hue}}, 85%, 55%)`;
      }}

      function findIndex(tArr, t) {{
        let lo = 0, hi = tArr.length - 1;
        while (lo < hi) {{
          const mid = (lo + hi + 1) >> 1;
          if (tArr[mid] <= t) lo = mid;
          else hi = mid - 1;
        }}
        return lo;
      }}

      // Build interactive HUD rows
      const hudItems = DATA.runs.map((run, idx) => {{
        const el = document.createElement("div");
        el.style.cssText = "background:#ffffff; border:1px solid #d0d0d0; border-radius:6px; padding:7px 9px; cursor:pointer; transition:opacity 0.15s;";
        el.innerHTML = `
          <div style="display:flex; justify-content:space-between; align-items:center;">
            <span style="font-weight:600; font-size:12px; color:#111111;">
              <span style="display:inline-block; width:9px; height:9px; border-radius:50%; background:${{run.color}}; margin-right:6px;"></span>${{run.name}}
            </span>
            <span class="val" style="font-family:monospace; font-size:11px; color:#555555;">—</span>
          </div>
          <div style="display:flex; justify-content:space-between; font-size:10px; color:#555555; margin-top:3px;">
            <span>${{run.controller}}</span>
            <span class="status">${{run.finished ? '🏁 META' : '⚠️ DNF'}}</span>
          </div>
        `;
        el.onclick = () => {{
          run.visible = !run.visible;
          el.style.opacity = run.visible ? "1.0" : "0.38";
          render();
        }};
        hud.appendChild(el);
        return {{ el, val: el.querySelector(".val"), status: el.querySelector(".status") }};
      }});

      function render() {{
        ctx.clearRect(0, 0, canvas.width, canvas.height);
        const mode = modeSel.value;

        // Subtle grid
        ctx.strokeStyle = "#ebebeb";
        ctx.lineWidth = 1;
        for (let gx = 0; gx < canvas.width; gx += 50) {{
          ctx.beginPath(); ctx.moveTo(gx, 0); ctx.lineTo(gx, canvas.height); ctx.stroke();
        }}
        for (let gy = 0; gy < canvas.height; gy += 50) {{
          ctx.beginPath(); ctx.moveTo(0, gy); ctx.lineTo(canvas.width, gy); ctx.stroke();
        }}

        // Ground Truth Track
        if (DATA.gt_x.length > 1) {{
          ctx.save();
          ctx.strokeStyle = "#888888";
          ctx.lineWidth = 3;
          ctx.setLineDash([7, 6]);
          ctx.beginPath();
          ctx.moveTo(toPxX(DATA.gt_x[0]), toPxY(DATA.gt_y[0]));
          for (let i = 1; i < DATA.gt_x.length; i++) {{
            ctx.lineTo(toPxX(DATA.gt_x[i]), toPxY(DATA.gt_y[i]));
          }}
          ctx.stroke();
          ctx.restore();

          // Start/Finish marker
          const sx = toPxX(DATA.gt_x[0]), sy = toPxY(DATA.gt_y[0]);
          ctx.fillStyle = "#111111";
          ctx.fillRect(sx - 4, sy - 4, 8, 8);
        }}

        // Draw runs
        DATA.runs.forEach((run, rIdx) => {{
          const hudRef = hudItems[rIdx];
          if (!run.visible || run.t.length === 0) return;

          const idx = findIndex(run.t, currentTime);
          const ended = currentTime >= run.t[run.t.length - 1];

          // Ghost full path (faint)
          ctx.strokeStyle = run.color + "26";
          ctx.lineWidth = 1.2;
          ctx.beginPath();
          ctx.moveTo(toPxX(run.x[0]), toPxY(run.y[0]));
          for (let i = 1; i < run.x.length; i++) {{
            ctx.lineTo(toPxX(run.x[i]), toPxY(run.y[i]));
          }}
          ctx.stroke();

          // Active path up to currentTime
          if (mode === "run") {{
            ctx.strokeStyle = run.color;
            ctx.lineWidth = 2.4;
            ctx.beginPath();
            ctx.moveTo(toPxX(run.x[0]), toPxY(run.y[0]));
            for (let i = 1; i <= idx; i++) {{
              ctx.lineTo(toPxX(run.x[i]), toPxY(run.y[i]));
            }}
            ctx.stroke();
          }} else {{
            ctx.lineWidth = 2.6;
            for (let i = 1; i <= idx; i++) {{
              ctx.strokeStyle = mode === "speed"
                ? heatColor(run.v[i] / DATA.max_speed, false)
                : heatColor(run.cte[i] / DATA.max_cte, true);
              ctx.beginPath();
              ctx.moveTo(toPxX(run.x[i - 1]), toPxY(run.y[i - 1]));
              ctx.lineTo(toPxX(run.x[i]), toPxY(run.y[i]));
              ctx.stroke();
            }}
          }}

          // Car position dot + heading arrow
          const cx = toPxX(run.x[idx]);
          const cy = toPxY(run.y[idx]);
          const prevIdx = Math.max(0, idx - 1);
          const angle = Math.atan2(toPxY(run.y[idx]) - toPxY(run.y[prevIdx]), toPxX(run.x[idx]) - toPxX(run.x[prevIdx]));

          ctx.save();
          ctx.translate(cx, cy);
          ctx.rotate(angle);
          ctx.fillStyle = run.color;
          ctx.strokeStyle = "#ffffff";
          ctx.lineWidth = 1.5;
          ctx.beginPath();
          ctx.moveTo(8, 0);
          ctx.lineTo(-5, 4.5);
          ctx.lineTo(-3, 0);
          ctx.lineTo(-5, -4.5);
          ctx.closePath();
          ctx.fill();
          ctx.stroke();
          ctx.restore();

          // DNF marker if stopped early
          if (ended && !run.finished) {{
            ctx.strokeStyle = "#d62728";
            ctx.lineWidth = 2.2;
            ctx.beginPath();
            ctx.moveTo(cx - 5, cy - 5); ctx.lineTo(cx + 5, cy + 5);
            ctx.moveTo(cx + 5, cy - 5); ctx.lineTo(cx - 5, cy + 5);
            ctx.stroke();
          }}

          // Update HUD telemetry
          const vNow = run.v[idx].toFixed(2);
          const cteNow = run.cte[idx].toFixed(3);
          hudRef.val.textContent = `${{vNow}} m/s | ${{cteNow}} m`;
          if (ended) {{
            hudRef.status.textContent = run.finished ? `🏁 ${{run.t[run.t.length - 1].toFixed(2)}}s` : `❌ DNF @ ${{run.t[run.t.length - 1].toFixed(2)}}s`;
          }} else {{
            hudRef.status.textContent = `⏱ ${{run.t[idx].toFixed(1)}}s`;
          }}
        }});

        timeLabel.textContent = `${{currentTime.toFixed(2)}} / ${{DATA.max_t.toFixed(2)}} s`;
        slider.value = currentTime;
      }}

      function loop(ts) {{
        if (!playing) return;
        if (lastFrameTs !== null) {{
          const dt = (ts - lastFrameTs) / 1000.0;
          currentTime += dt * parseFloat(speedSel.value);
          if (currentTime >= DATA.max_t) {{
            currentTime = DATA.max_t;
            playing = false;
            playBtn.textContent = "▶ Start";
            playBtn.style.background = "#238636";
          }}
          render();
        }}
        lastFrameTs = ts;
        if (playing) requestAnimationFrame(loop);
      }}

      playBtn.onclick = () => {{
        if (currentTime >= DATA.max_t) currentTime = 0;
        playing = !playing;
        playBtn.textContent = playing ? "⏸ Pauza" : "▶ Start";
        playBtn.style.background = playing ? "#9e6a03" : "#238636";
        lastFrameTs = null;
        if (playing) requestAnimationFrame(loop);
      }};

      resetBtn.onclick = () => {{
        playing = false;
        playBtn.textContent = "▶ Start";
        playBtn.style.background = "#238636";
        currentTime = 0;
        render();
      }};

      slider.oninput = () => {{
        currentTime = parseFloat(slider.value);
        render();
      }};

      modeSel.onchange = () => {{
        if (modeSel.value === "run") {{
          legendBar.textContent = "Linia przerywana: Ground Truth | ▲ Pozycja aktualna | ✕ Koniec DNF";
        }} else if (modeSel.value === "speed") {{
          legendBar.textContent = `Prędkość: Czerwony (0 m/s) → Zielony (${{DATA.max_speed}} m/s)`;
        }} else {{
          legendBar.textContent = `Błąd CTE: Zielony (0.00 m) → Czerwony (≥${{DATA.max_cte}} m)`;
        }}
        render();
      }};

      // Show full-lap preview initially so trajectories are immediately visible
      currentTime = DATA.max_t;
      render();
    }})();
    </script>
    """
    return HTML(html)


def show_replay_player(data: DashboardData, max_runs: int = 30) -> None:
    display(build_replay_player(data.view, data.trajs, data.gt, data.colors, max_runs=max_runs))


def show_pareto_and_ranking(data: DashboardData) -> None:
    view = data.view
    colors = data.colors
    finished = view[view["finished"]].copy()
    fig, axes = plt.subplots(1, 2, figsize=(13.5, 5.2))

    # --- Wykres 1: Pareto z izoliniami Score ---
    ax = axes[0]
    if finished.empty:
        ax.text(0.5, 0.5, "Brak ukończonych przejazdów", ha="center", va="center", transform=ax.transAxes)
    else:
        min_t = max(float(finished["lap_time_s"].min()), 1e-9)
        min_rmse = max(float(finished["cte_rmse_m"].min()), 1e-9)
        w = float(np.clip(data.score_time_weight, 0.0, 1.0))
        t_grid = np.linspace(min_t * 0.95, finished["lap_time_s"].max() * 1.08, 120)
        r_grid = np.linspace(min_rmse * 0.90, finished["cte_rmse_m"].max() * 1.12, 120)
        TT, RR = np.meshgrid(t_grid, r_grid)
        SS = w * (TT / min_t) + (1.0 - w) * (RR / min_rmse)
        cs = ax.contour(TT, RR, SS, levels=[1.05, 1.15, 1.30, 1.50, 1.80], colors="#bdbdbd", linestyles="--", linewidths=1)
        ax.clabel(cs, inline=True, fontsize=8, fmt="score=%.2f")

        pf = finished.sort_values(["lap_time_s", "cte_rmse_m"])
        pareto_pts = []
        best_r = float("inf")
        for r in pf.itertuples(index=False):
            if r.cte_rmse_m <= best_r:
                pareto_pts.append((r.lap_time_s, r.cte_rmse_m))
                best_r = r.cte_rmse_m
        if len(pareto_pts) > 1:
            px, py = zip(*pareto_pts)
            ax.plot(px, py, color="#2ca02c", ls=":", lw=1.8, alpha=0.8, label="Front Pareto")

        for row in finished.itertuples(index=False):
            ax.scatter(row.lap_time_s, row.cte_rmse_m, s=95, color=colors[row.run_name], edgecolors="#ffffff", linewidth=1.2, zorder=4)
            ax.annotate(
                f"{row.run_name} ({row.score:.2f})",
                (row.lap_time_s, row.cte_rmse_m),
                fontsize=8.5,
                xytext=(6, 4),
                textcoords="offset points",
            )

    ax.set_xlabel("Czas okrążenia [s]")
    ax.set_ylabel("CTE RMSE [m]")
    ax.set_title("Kompromis Czas vs Dokładność (izolinie = Score)")
    ax.grid(True, alpha=0.4)

    # --- Wykres 2: Porównanie słupkowe Czas i RMSE ---
    ax2 = axes[1]
    plot_df = view.iloc[::-1].reset_index(drop=True)
    y_pos = np.arange(len(plot_df))
    bar_colors = [colors[n] for n in plot_df["run_name"]]

    bars = ax2.barh(y_pos, plot_df["cte_rmse_m"], color=bar_colors, height=0.62, edgecolor="none")
    ax2.set_yticks(y_pos)
    ax2.set_yticklabels(plot_df["run_name"], fontsize=9)
    ax2.set_xlabel("CTE RMSE [m]")
    ax2.set_title("CTE RMSE oraz czas okrążenia / status")
    ax2.grid(True, axis="x", alpha=0.4)

    x_max = plot_df["cte_rmse_m"].max() if len(plot_df) and not plot_df["cte_rmse_m"].isna().all() else 1.0
    ax2.set_xlim(0, x_max * 1.32)
    for bar, row in zip(bars, plot_df.itertuples(index=False)):
        if pd.isna(row.cte_rmse_m):
            continue
        if row.finished:
            tag = f"{row.lap_time_s:.2f}s"
        else:
            reason = str(getattr(row, "fail_reason", "")).strip()
            tag = f"DNF:{reason} ({row.completion_pct:.0f}%)" if reason else f"DNF ({row.completion_pct:.0f}%)"
        ax2.text(
            bar.get_width() + x_max * 0.02,
            bar.get_y() + bar.get_height() / 2,
            f"{row.cte_rmse_m:.3f}m | {tag}",
            va="center",
            fontsize=8.5,
            color="#222222" if row.finished else "#d62728",
        )

    fig.tight_layout()
    plt.show()


def show_telemetry(data: DashboardData) -> None:
    fig, axes = plt.subplots(1, 2, figsize=(15, 4.8))

    for row in data.view.itertuples(index=False):
        traj = data.trajs.get(row.run_name)
        if traj is None or traj.empty:
            continue
        c = data.colors[row.run_name]
        axes[0].plot(traj["t"], traj["cte"], color=c, lw=1.3, label=row.run_name)
        axes[1].plot(traj["t"], traj["speed"], color=c, lw=1.3, label=row.run_name)

    axes[0].axhline(0, color="#888888", lw=0.8, ls="--")
    axes[0].set_title("Błąd poprzeczny (CTE) vs czas")
    axes[0].set_xlabel("t [s]")
    axes[0].set_ylabel("CTE [m]")
    axes[0].grid(True, alpha=0.35)

    axes[1].set_title("Profil prędkości vs czas")
    axes[1].set_xlabel("t [s]")
    axes[1].set_ylabel("v [m/s]")
    axes[1].grid(True, alpha=0.35)
    axes[1].legend(fontsize=7.5, loc="best")

    fig.tight_layout()
    plt.show()


def show_parameter_sensitivity(data: DashboardData) -> None:
    if data.params_df.empty:
        print("Brak plików params.yaml do analizy wrażliwości.")
        return

    merged = data.view.merge(data.params_df, left_on="run_name", right_index=True, how="left")
    for ctrl, sub in merged.groupby("controller", sort=False):
        if len(sub) < 2:
            continue
        varied = []
        for col in data.params_df.columns:
            if col in sub.columns:
                vals = pd.to_numeric(sub[col], errors="coerce")
                if vals.notna().sum() >= 2 and vals.nunique(dropna=True) >= 2:
                    varied.append(col)
        if not varied:
            print(f"[{ctrl}] Brak zróżnicowanych parametrów numerycznych.")
            continue

        ncols = len(varied)
        fig, axes = plt.subplots(
            2, ncols,
            figsize=(max(9.5, 3.6 * ncols), 6.2),
            sharex="col",
            squeeze=False,
        )
        fig.suptitle(f"Wpływ parametrów na wyniki — {ctrl}", fontsize=13, color="#111111")

        for idx, pcol in enumerate(varied):
            ax_cte = axes[0][idx]
            ax_time = axes[1][idx]

            x_vals = pd.to_numeric(sub[pcol], errors="coerce")
            valid = x_vals.notna()
            s_fin = sub[valid & sub["finished"]].copy()
            s_dnf = sub[valid & ~sub["finished"]].copy()

            if len(s_fin):
                xf = pd.to_numeric(s_fin[pcol])
                ax_cte.scatter(xf, s_fin["cte_rmse_m"], color="#1f77b4", s=55, label="META", zorder=4)
            if len(s_dnf):
                xd = pd.to_numeric(s_dnf[pcol])
                ax_cte.scatter(xd, s_dnf["cte_rmse_m"], color="#d62728", marker="x", s=70, label="DNF", zorder=5)
            ax_cte.set_title(pcol, fontsize=11)
            ax_cte.grid(True, alpha=0.5)
            if idx == 0:
                ax_cte.set_ylabel("CTE RMSE [m]")
                if len(s_fin) or len(s_dnf):
                    ax_cte.legend(fontsize=8, loc="best")

            if len(s_fin):
                xf = pd.to_numeric(s_fin[pcol])
                ax_time.scatter(xf, s_fin["lap_time_s"], color="#ff7f0e", marker="s", s=50, label="META", zorder=4)
            else:
                ax_time.text(
                    0.5, 0.5, "Brak ukończonych",
                    ha="center", va="center", transform=ax_time.transAxes,
                    fontsize=9, color="#666666",
                )
            ax_time.set_xlabel(pcol)
            ax_time.grid(True, alpha=0.5)
            if idx == 0:
                ax_time.set_ylabel("Czas okrążenia [s]")
                if len(s_fin):
                    ax_time.legend(fontsize=8, loc="best")

        fig.tight_layout()
        plt.show()
