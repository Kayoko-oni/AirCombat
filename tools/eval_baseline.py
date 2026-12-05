"""基线评估工具：headless 多 seed × 多 repeat。

用法：
    python tools/eval_baseline.py --seeds 1000-1019 --repeats 3 --seconds 40 \
        --out ../aircombat_notes/guide/baseline_v1.json
    python tools/eval_baseline.py --rescore ../aircombat_notes/guide/baseline_v1.json

评分（S6.10b，基地优先）：
    score = base_health + 10*存活雷达 + 6*attackers_killed - 2*defenders_killed
            - 100（基地被毁时）
legacy_score（旧公式，仅对照）：
    被毁： -40 + 8a - 8d；否则 0.4*hp + 12a - 8d；a=d=0 且 hp>95 再 -10。
"""

from __future__ import annotations

import argparse
import copy
import hashlib
import json
import random
import statistics
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))

import numpy as np
import yaml  # noqa: E402




def parse_seeds(text: str) -> list[int]:
    seeds: list[int] = []
    for part in text.split(","):
        part = part.strip()
        if not part:
            continue
        if "-" in part:
            lo, hi = part.split("-", 1)
            seeds.extend(range(int(lo), int(hi) + 1))
        else:
            seeds.append(int(part))
    return seeds


def alive_radar_count(m: dict) -> int:
    return sum(1 for r in (m.get("radars") or []) if not r.get("destroyed", False))


def compute_score(m: dict) -> float:
    """S6.10b：基地优先评分（纯函数，可离线重算）。"""
    score = (float(m["base_health"])
             + 10.0 * alive_radar_count(m)
             + 6.0 * float(m["attackers_killed"])
             - 2.0 * float(m["defenders_killed"]))
    if m.get("base_destroyed"):
        score -= 100.0
    return score


def score_of(m: dict) -> float:
    a = int(m["attackers_killed"])
    d = int(m["defenders_killed"])
    if m["base_destroyed"]:
        score = -40.0 + 8.0 * a - 8.0 * d
    else:
        score = 0.40 * float(m["base_health"]) + 12.0 * a - 8.0 * d
    if a == 0 and d == 0 and float(m["base_health"]) > 95.0:
        score -= 10.0
    return score


def rescore(path: str) -> dict:
    """离线重算两种分数（不启动仿真）。"""
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    records = data.get("records") or []
    new_scores = [compute_score(r) for r in records]
    legacy_scores = [score_of(r) for r in records]
    out = {"n": len(records),
           "score": {"mean": statistics.fmean(new_scores),
                     "std": statistics.pstdev(new_scores) if len(new_scores) > 1 else 0.0},
           "legacy_score": {"mean": statistics.fmean(legacy_scores),
                            "std": statistics.pstdev(legacy_scores) if len(legacy_scores) > 1 else 0.0}}
    print(f"{path}: n={out['n']}")
    print("score        mean=%.2f std=%.2f" % (out["score"]["mean"], out["score"]["std"]))
    print("legacy_score mean=%.2f std=%.2f" % (out["legacy_score"]["mean"], out["legacy_score"]["std"]))
    return out


def main_eval(args: argparse.Namespace) -> dict:
    import main  # 延迟导入：--rescore 不加载仿真栈

    base_cfg = main.load_config(REPO / "config.yaml")   # S8b-4a：吃 AIRCOMBAT_SCENE 覆盖
    import os
    scene_name = ((base_cfg.get("scene") or {}).get("name") or "default") \
        if os.environ.get("AIRCOMBAT_SCENE", "").strip() else "default"
    config_sha = hashlib.sha256(
        yaml.safe_dump(base_cfg, sort_keys=True, allow_unicode=True).encode("utf-8")
    ).hexdigest()
    display_only = bool((base_cfg.get("scene") or {}).get("display_only", False))
    print(f"[Scene] name={scene_name} config_sha256={config_sha[:16]}...")
    if display_only:
        print("[eval] display-only scene: scores are not comparable to baseline")
    base_cfg["simulation"]["duration"] = float(args.seconds)
    main.Open3DDisplay = None          # 强制 headless，避免任何窗口

    records = []
    per_seed = []
    t_start = time.perf_counter()
    for seed in parse_seeds(args.seeds):
        scores = []
        legacy_scores = []
        for rep in range(args.repeats):
            rng_seed = seed + rep * 100000
            random.seed(rng_seed)
            np.random.seed(rng_seed)
            cfg = copy.deepcopy(base_cfg)
            t0 = time.perf_counter()
            m = main.run_simulation(cfg)
            wall = time.perf_counter() - t0
            score = compute_score(m)
            legacy = score_of(m)
            scores.append(score)
            legacy_scores.append(legacy)
            records.append({"seed": seed, "rep": rep, "rng_seed": rng_seed,
                            "score": score, "legacy_score": legacy,
                            "wall_seconds": round(wall, 3),
                            **{k: m[k] for k in ("base_health", "base_destroyed", "base_hits",
                                                 "frames", "sim_seconds", "attackers_killed",
                                                 "defenders_killed")},
                            "radars": m["radars"]})
        per_seed.append({"seed": seed, "scores": scores,
                         "mean": statistics.fmean(scores),
                         "std": statistics.pstdev(scores) if len(scores) > 1 else 0.0,
                         "legacy_mean": statistics.fmean(legacy_scores)})
    wall_total = time.perf_counter() - t_start
    all_scores = [r["score"] for r in records]
    result = {
        "params": {"seeds": args.seeds, "repeats": args.repeats, "seconds": args.seconds},
        "scene": scene_name,
        "display_only": display_only,
        "config_sha256": config_sha,
        "per_seed": per_seed,
        "overall": {"mean": statistics.fmean(all_scores),
                    "std": statistics.pstdev(all_scores) if len(all_scores) > 1 else 0.0,
                    "n": len(all_scores),
                    "legacy_mean": statistics.fmean(r["legacy_score"] for r in records),
                    "legacy_std": (statistics.pstdev([r["legacy_score"] for r in records])
                                   if len(records) > 1 else 0.0)},
        "wall_seconds_total": round(wall_total, 2),
        "records": records,
    }
    if args.out:
        out = Path(args.out)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")
    return result


def build_argparser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description="AirCombat 基线评估（headless）")
    ap.add_argument("--seeds", default="1000-1019", help="如 1000-1019 或 1000,1002")
    ap.add_argument("--repeats", type=int, default=3)
    ap.add_argument("--seconds", type=float, default=40.0)
    ap.add_argument("--out", default=None)
    ap.add_argument("--rescore", default=None, help="离线重算已有 JSON 的两种分数")
    return ap


if __name__ == "__main__":
    args = build_argparser().parse_args()
    if args.rescore:
        rescore(args.rescore)
        raise SystemExit(0)
    res = main_eval(args)
    print("per_seed:", [(s["seed"], round(s["mean"], 2), round(s["std"], 2)) for s in res["per_seed"]])
    print("overall: mean=%.2f std=%.2f n=%d" % (
        res["overall"]["mean"], res["overall"]["std"], res["overall"]["n"]))
    print("wall_total=%.2fs" % res["wall_seconds_total"])
