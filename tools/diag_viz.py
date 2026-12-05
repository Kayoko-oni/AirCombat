"""S0 可视化诊断（只读）：static 静态取证 / sim 无窗口运行时取证。"""

from __future__ import annotations

import argparse, copy, json, os, re, subprocess, sys, time  # noqa: E401
from pathlib import Path
from types import SimpleNamespace

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))
PATH_KEYS = ("show_paths", "_cbs_path", "_cbs_goal", "_avoid_path")
DEF_TYPES = {"InterceptorDrone": "interceptor", "ScoutDrone": "scout"}
def static_probe() -> dict:
    """扫描 Visual/*.py：计数与几何名（只读）。"""
    occ = consumers = 0
    refs = {k: 0 for k in PATH_KEYS}
    geoms: list[str] = []
    files = sorted((REPO / "Visual").glob("*.py"))
    for f in files:
        for line in f.read_text(encoding="utf-8").splitlines():
            for k in PATH_KEYS:
                refs[k] += line.count(k)
            if "show_paths" in line:
                occ += line.count("show_paths")
                s = line.strip()
                if not (s.startswith("self.show_paths =") or s.startswith("print(")):
                    consumers += 1
            for m in re.finditer(r"add_geometry\(\s*f?[\"']([^\"'{]+)", line):
                if m.group(1) not in geoms:
                    geoms.append(m.group(1))
    return {"show_paths_occurrences": occ, "show_paths_consumers": consumers,
            "cbs_path_refs": refs["_cbs_path"] + refs["_cbs_goal"],
            "avoid_path_refs": refs["_avoid_path"], "geometry_names": geoms}

class DisplayStub:
    """与 Open3DDisplay 同签名的无窗口替身；map_grid 真实生成。"""

    INSTANCES: list = []

    def __init__(self, map_size=(1000, 1000), obj_model_path=None,
                 enable_trails=True, enable_dashed_lines=True):
        self.map_size, self.obj_model_path = map_size, obj_model_path
        self.is_open, self.map_grid = True, None
        self.app = SimpleNamespace(run_one_tick=lambda: True)
        self.update_calls = self.update_exceptions = 0
        self.followers_now = self.followers_peak = 0
        self.paths_ever = set()   # 历史上拿过 _cbs_path 的机体名（S7b：语义与 paths_at_end 分开）
        self.base_health = None
        self.drones, self.defs = [], {}
        DisplayStub.INSTANCES.append(self)
    def open_window(self) -> None: pass
    def _init_map_data(self) -> None:
        """S8-0d：与真实 display 共用 load_background（配置驱动），失败才回退随机建筑。"""
        try:
            import main
            from utils.background_loader import load_background
            cfg = main.load_config(REPO / "config.yaml")   # S8b-4b：认 AIRCOMBAT_SCENE
            bg = load_background(cfg, path=self.obj_model_path)   # None 时读 visual.background_asset
            self.map_grid = bg.grid
        except Exception as exc:
            import logging
            logging.getLogger(__name__).warning(
                "diag map load failed: %s; using random buildings", exc)
            from utils.map_grid import MapGrid
            from utils.map_loader import generate_buildings
            self.map_grid = MapGrid(generate_buildings(), cell_size=5.0)

    def update(self, drones, detections, base_health, base_position) -> None:
        self.update_calls += 1
        try:
            self.drones, self.base_health = list(drones), base_health
            self.followers_now = sum(getattr(d, "_path_follower", None) is not None for d in drones)
            self.followers_peak = max(self.followers_peak, self.followers_now)
            for _d in drones:
                if getattr(_d, "_cbs_path", None):
                    self.paths_ever.add(_d.name)
            for d in drones:
                kind = DEF_TYPES.get(getattr(d, "drone_type", ""))
                if not kind:
                    continue
                rec = self.defs.setdefault(d.name, {"kind": kind, "first": None,
                                                    "last": None, "active": False})
                rec["first"] = rec["first"] or tuple(getattr(d, "position", (0, 0, 0))[:3])
                rec["last"] = tuple(getattr(d, "position", (0, 0, 0))[:3])
                rec["active"] = rec["active"] or bool(
                    getattr(d, "_assigned_target", None) or getattr(d, "_cbs_path", None))
        except Exception:
            self.update_exceptions += 1
    def close_window(self) -> None: pass

def sim_probe(seconds: float, out: Path | None, seed: int | None = None) -> dict:
    os.environ.setdefault("OPEN3D_DISABLED", "1")
    import yaml, main
    import algorithms.cbs_pathplan as cbs

    cfg = copy.deepcopy(main.load_config(REPO / "config.yaml"))   # S8b-4b：认 AIRCOMBAT_SCENE
    cfg["simulation"]["duration"] = float(seconds)
    if seed is not None:                      # 固定出生随机，保证同参可复现
        import random as _random
        _random.seed(seed)
        import numpy as _np
        _np.random.seed(seed)
    st = {"calls": 0, "any_path": 0, "agents_in": 0, "agents_planned": 0,
          "full": 0, "sec": 0.0}
    orig = cbs.cbs_plan_schedules

    def wrapped(agents, *a, **kw):
        t0 = time.perf_counter()
        plans = orig(agents, *a, **kw)
        planned = sum(1 for p in (plans or []) if p)
        st["calls"] += 1
        st["sec"] += time.perf_counter() - t0
        st["agents_in"] += len(agents)
        st["agents_planned"] += planned
        st["any_path"] += bool(planned)
        st["full"] += bool(agents) and planned == len(agents)
        return plans

    cbs.cbs_plan_schedules = wrapped
    main.Open3DDisplay = DisplayStub
    t0 = time.perf_counter()
    try:
        main.run_simulation(cfg)
    finally:
        cbs.cbs_plan_schedules = orig
    actual = time.perf_counter() - t0

    d = DisplayStub.INSTANCES[-1] if DisplayStub.INSTANCES else None
    dstats = {k: {"total": 0, "moving": 0, "stuck": 0, "idle": 0} for k in DEF_TYPES.values()}
    for rec in (d.defs.values() if d else []):
        row = dstats[rec["kind"]]; row["total"] += 1
        disp = sum((x - y) ** 2 for x, y in zip(rec["first"], rec["last"])) ** 0.5
        row["idle" if not rec["active"] else ("stuck" if disp < 1.0 else "moving")] += 1
    g = lambda k, dv=0: getattr(d, k, dv) if d else dv
    sim = {"seed": seed, "requested_seconds": seconds, "actual_seconds": round(actual, 2),
           "ended_early": bool((g("base_health", 0) or 0) <= 0 or actual < seconds - 0.5),
           "update_calls": g("update_calls"), "update_exceptions": g("update_exceptions"),
           "cbs_calls": st["calls"], "cbs_any_path_calls": st["any_path"],
           "cbs_agents_in": st["agents_in"], "cbs_agents_planned": st["agents_planned"],
           "full_coverage_calls": st["full"], "cbs_avg_ms": round(st["sec"] / max(1, st["calls"]) * 1000, 1),
           "followers_now": g("followers_now"), "followers_peak": g("followers_peak"),
           "paths_at_end": sum(1 for x in (d.drones if d else []) if getattr(x, "_cbs_path", None)),
           "ever_had_path": len(d.paths_ever) if d else 0,
           "defenders": dstats}
    head = subprocess.run(["git", "-C", str(REPO), "rev-parse", "HEAD"],
                          capture_output=True, text=True).stdout.strip()
    result = {"commit": head, "static": static_probe(), "sim": sim}
    if out is not None:
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")
    return result

def main() -> None:
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("static")
    sp = sub.add_parser("sim")
    sp.add_argument("--seconds", type=float, default=15.0)
    sp.add_argument("--out", default=None)
    sp.add_argument("--seed", type=int, default=None)
    a = ap.parse_args()
    if a.cmd == "static":
        for k, v in static_probe().items():
            print(f"{k:26s}= {v}")
        return
    s = sim_probe(a.seconds, Path(a.out) if a.out else None, a.seed)["sim"]
    print(f"requested={s['requested_seconds']:g}s actual={s['actual_seconds']}s ended_early={s['ended_early']} "
          f"update_calls={s['update_calls']} exceptions={s['update_exceptions']}")
    print(f"cbs_calls={s['cbs_calls']} any_path={s['cbs_any_path_calls']} agents_in={s['cbs_agents_in']} "
          f"planned={s['cbs_agents_planned']} full={s['full_coverage_calls']} avg={s['cbs_avg_ms']}ms")
    print(f"followers_now={s['followers_now']} peak={s['followers_peak']} "
          f"paths_at_end={s['paths_at_end']} ever_had_path={s['ever_had_path']}")
    for k, v in s["defenders"].items():
        if v["total"]:
            print(f"defenders[{k}]: total={v['total']} moving={v['moving']} stuck={v['stuck']} idle={v['idle']}")

if __name__ == "__main__":
    main()
