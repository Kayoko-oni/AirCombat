from __future__ import annotations 

import time
from dataclasses import dataclass 
from importlib import import_module
import math
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

try:
    from scipy.optimize import linear_sum_assignment
except ImportError:  # 兼容仅安装 NumPy 的旧版离线实验环境
    linear_sum_assignment = None

_MAX_BATTERY_REF = 120.0
_MAX_HEALTH_REF = 150.0
_MAX_SPEED_REF = 40.0
_MAX_ATTACK_POWER_REF = 30.0

try:
    _geometry_module = import_module("utils.geometry")
    _geo_to_local_enu = getattr(_geometry_module, "geodetic_to_local_enu")
except Exception:
    _geo_to_local_enu = None


@dataclass(frozen=True)
class AssignmentResult:
    """任务分配求解结果容器。"""

    task_to_agent: np.ndarray
    total_utility: float
    iterations: int
    runtime_seconds: float
    epsilon_schedule: List[float]

    def to_dict(self) -> dict:
        return {
            "task_to_agent": self.task_to_agent.tolist(),
            "total_utility": self.total_utility,
            "iterations": self.iterations,
            "runtime_seconds": self.runtime_seconds,
            "epsilon_schedule": self.epsilon_schedule,
        }


@dataclass
class ImprovedAuctionConfig:
    """改进拍卖算法配置参数。"""

    epsilon_start: float = 1.0
    epsilon_end: float = 1e-3
    epsilon_decay: float = 0.2
    max_iterations_per_phase: int = 20_000
    regret_weight: float = 0.1
    warm_start: bool = True
    warm_start_fraction: float = 0.35
    enable_local_refine: bool = True
    local_refine_rounds: int = 5
    communication_range: float = 280.0
    comm_soft_decay: float = 100.0
    top_k_proposers: int = 2
    max_operational_distance: float = 1200.0
    response_distance_weight: float = 0.55
    response_energy_weight: float = 0.30
    response_health_weight: float = 0.15
    response_threshold: float = 0.30
    attention_temperature: float = 0.70
    distance_weight: float = 1.0
    height_weight: float = 1.0
    use_geographic_coords: bool = False
    geo_origin_lat: float = 0.0
    geo_origin_lon: float = 0.0
    geo_origin_alt: float = 0.0
    position_noise_std: float = 0.0
    enable_los: bool = True
    los_height_margin: float = 2.0
    los_blocked_penalty: float = 60.0
    enable_relative_speed: bool = True
    relative_speed_weight: float = 10.0
    relative_speed_ref: float = 25.0
    enable_spatial_partition: bool = True
    spatial_cell_size: float = 120.0
    spatial_query_radius: float = 0.0
    out_of_range_penalty: float = 1.0e6
    urgency_weight: float = 35.0
    load_balance_weight: float = 18.0
    feasibility_weight: float = 16.0
    attention_weight: float = 22.0
    non_responder_penalty: float = 55.0
    sticky_assignment_bonus: float = 10.0
    reassignment_penalty: float = 6.0
    solver: str = "auction"  # 旧实验脚本默认使用拍卖，项目配置显式启用 exact。

    def __post_init__(self):
        if self.solver not in ("exact", "auction"):
            raise ValueError("assignment.solver must be 'exact' or 'auction'")
        if self.solver == "exact" and linear_sum_assignment is None:
            import warnings
            warnings.warn("SciPy unavailable, falling back to auction matching", RuntimeWarning)
            self.solver = "auction"


class ImprovedAuctionSolver:
    """改进拍卖算法（含 epsilon 缩放与局部交换精修）。

    目标：在一对一约束下最大化总效用。
    约束：每个任务必须分配给且仅分配给一个智能体；每个智能体最多执行一个任务。
    适用：支持 n_agents >= n_tasks 的非方阵输入。
    """

    def __init__(self, config: ImprovedAuctionConfig | None = None):
        self.config = config or ImprovedAuctionConfig()

    def solve(self, utility: np.ndarray) -> AssignmentResult:
        # 入口处统一做校验和类型归一化，避免后续重复判断。
        utility = self._validate_utility(utility)
        n_agents, n_tasks = utility.shape

        if n_agents < n_tasks:
            raise ValueError(
                "utility must satisfy n_agents >= n_tasks for one-to-one assignment"
            )

        started_at = time.perf_counter()
        square_utility, n_real_tasks = self._pad_to_square(utility)

        # owner_of_task[j] = i 表示任务 j 当前由智能体 i 持有。
        # task_of_agent[i] = j 表示智能体 i 当前持有任务 j。
        owner_of_task = np.full(n_agents, -1, dtype=np.int32)
        task_of_agent = np.full(n_agents, -1, dtype=np.int32)
        # 拍卖机制中的对偶价格。
        prices = np.zeros(n_agents, dtype=np.float64)

        if self.config.warm_start:
            self._greedy_warm_start(
                utility=square_utility,
                owner_of_task=owner_of_task,
                task_of_agent=task_of_agent,
                n_real_tasks=n_real_tasks,
            )

        epsilon_schedule = self._build_epsilon_schedule()
        total_iterations = 0

        # 从大 epsilon 到小 epsilon 分阶段求解，兼顾收敛速度与精度。
        for epsilon in epsilon_schedule:
            iters = self._auction_phase(
                utility=square_utility,
                owner_of_task=owner_of_task,
                task_of_agent=task_of_agent,
                prices=prices,
                epsilon=epsilon,
            )
            total_iterations += iters

        task_to_agent = owner_of_task[:n_real_tasks].copy()

        # 局部两两交换可修复竞价阶段可能遗留的次优匹配。
        if self.config.enable_local_refine:
            self._local_swap_refine(utility, task_to_agent, self.config.local_refine_rounds)

        total_utility = float(
            utility[task_to_agent, np.arange(n_real_tasks, dtype=np.int32)].sum()
        )

        runtime_seconds = time.perf_counter() - started_at
        return AssignmentResult(
            task_to_agent=task_to_agent,
            total_utility=total_utility,
            iterations=total_iterations,
            runtime_seconds=runtime_seconds,
            epsilon_schedule=epsilon_schedule,
        )

    def _validate_utility(self, utility: np.ndarray) -> np.ndarray:
        if not isinstance(utility, np.ndarray):
            utility = np.asarray(utility, dtype=np.float64)

        if utility.ndim != 2:
            raise ValueError("utility must be a 2D matrix")

        if utility.shape[0] == 0 or utility.shape[1] == 0:
            raise ValueError("utility matrix must be non-empty")

        if not np.isfinite(utility).all():
            raise ValueError("utility contains NaN or Inf values")

        return utility.astype(np.float64, copy=False)

    def _pad_to_square(self, utility: np.ndarray) -> Tuple[np.ndarray, int]:
        n_agents, n_tasks = utility.shape
        if n_agents == n_tasks:
            return utility, n_tasks

        # 用“虚拟任务”补齐方阵，便于统一拍卖流程。
        padded = np.zeros((n_agents, n_agents), dtype=np.float64)
        padded[:, :n_tasks] = utility
        return padded, n_tasks

    def _build_epsilon_schedule(self) -> list[float]:
        cfg = self.config
        if cfg.epsilon_start <= 0 or cfg.epsilon_end <= 0:
            raise ValueError("epsilon_start and epsilon_end must be positive")

        if cfg.epsilon_start < cfg.epsilon_end:
            raise ValueError("epsilon_start must be >= epsilon_end")

        if not (0 < cfg.epsilon_decay < 1):
            raise ValueError("epsilon_decay must be in (0, 1)")

        # 乘法降温：eps_{k+1} = max(eps_end, eps_k * decay)。
        schedule = [cfg.epsilon_start]
        while schedule[-1] > cfg.epsilon_end:
            next_eps = max(cfg.epsilon_end, schedule[-1] * cfg.epsilon_decay)
            if abs(next_eps - schedule[-1]) < 1e-12:
                break
            schedule.append(next_eps)

        if schedule[-1] != cfg.epsilon_end:
            schedule.append(cfg.epsilon_end)

        return schedule

    def _greedy_warm_start(
        self,
        utility: np.ndarray,
        owner_of_task: np.ndarray,
        task_of_agent: np.ndarray,
        n_real_tasks: int,
    ) -> None:
        if not (0.0 < self.config.warm_start_fraction <= 1.0):
            raise ValueError("warm_start_fraction must be in (0, 1]")

        if n_real_tasks <= 0:
            return

        target = int(np.ceil(n_real_tasks * self.config.warm_start_fraction))
        target = max(1, min(target, n_real_tasks))

        # 仅在真实任务上做部分热启动，保留后续全局优化空间。
        real_block = utility[:, :n_real_tasks]
        n_agents = utility.shape[0]
        pairs = np.dstack(
            np.unravel_index(np.argsort(real_block.ravel())[::-1], (n_agents, n_real_tasks))
        )[0]

        assigned_count = 0

        for agent_idx, task_idx in pairs:
            if task_of_agent[agent_idx] != -1:
                continue
            if owner_of_task[task_idx] != -1:
                continue

            task_of_agent[agent_idx] = task_idx
            owner_of_task[task_idx] = agent_idx

            assigned_count += 1
            if assigned_count >= target:
                break

    def _auction_phase(
        self,
        utility: np.ndarray,
        owner_of_task: np.ndarray,
        task_of_agent: np.ndarray,
        prices: np.ndarray,
        epsilon: float,
    ) -> int:
        n = utility.shape[0]
        iterations = 0
        unassigned = np.flatnonzero(task_of_agent == -1).tolist()
        if not unassigned:
            return 0
        net_values = np.empty(n, dtype=utility.dtype)
        # utility 在本方法内只读，因此各行的均值在整个 phase 中是常量。
        # 提前算一次，避免内层循环每轮重复调用 np.mean。
        row_means = utility.mean(axis=1)

        for _ in range(self.config.max_iterations_per_phase):
            # 仅让当前未分配的智能体重新出价。
            if not unassigned:
                break

            displaced = []
            for agent_idx in unassigned:
                # 标准拍卖净值：效用减去当前价格。
                np.subtract(utility[agent_idx], prices, out=net_values)
                best_task = int(net_values.argmax())
                best_value = float(net_values[best_task])

                if n == 1:
                    second_best_value = best_value
                else:
                    net_values[best_task] = -np.inf
                    second_best_value = float(net_values.max())

                # regret 项会增强“明显更优”候选任务的出价强度。
                regret = max(0.0, float(utility[agent_idx, best_task] - row_means[agent_idx]))
                bid_increment = (best_value - second_best_value) + epsilon * (
                    1.0 + self.config.regret_weight * regret
                )
                prices[best_task] += bid_increment

                prev_owner = int(owner_of_task[best_task])
                owner_of_task[best_task] = agent_idx
                task_of_agent[agent_idx] = best_task

                if prev_owner != -1:
                    # 被抢占任务的原持有者变为未分配，下一轮继续竞价。
                    task_of_agent[prev_owner] = -1
                    displaced.append(prev_owner)

                iterations += 1
            # Only displaced owners bid next. Keep the same order as flatnonzero.
            unassigned = sorted(displaced)

        if np.any(task_of_agent == -1):
            raise RuntimeError(
                "auction phase did not converge. Increase max_iterations_per_phase."
            )

        return iterations

    def _local_swap_refine(
        self,
        utility: np.ndarray,
        task_to_agent: np.ndarray,
        max_rounds: int,
    ) -> None:
        n_tasks = task_to_agent.size
        # Keep sequential swap decisions and tie order. Avoid two NumPy scalar
        # conversions and four 2D array lookups in every inner iteration.
        owners = task_to_agent.tolist()
        scores = utility.tolist()
        for _ in range(max_rounds):
            improved = False
            for task_a in range(n_tasks - 1):
                a = scores[owners[task_a]]
                for task_b in range(task_a + 1, n_tasks):
                    b = scores[owners[task_b]]
                    if a[task_b]+b[task_a] > a[task_a]+b[task_b]+1e-12:
                        owners[task_a], owners[task_b] = owners[task_b], owners[task_a]
                        a = b
                        improved = True

            if not improved:
                break
        task_to_agent[:] = owners


def greedy_assignment(
    defenders: List[Any],
    attackers: List[Any],
    config: ImprovedAuctionConfig | None = None,
    map_grid: Optional[Any] = None,
    jammed_mask: Optional[np.ndarray] = None,
) -> Dict[str, Optional[Any]]:
    """按相同效用矩阵进行精确匹配或改进拍卖。

    参数:
        defenders:      防守方无人机列表
        attackers:      进攻方无人机列表
        config:         算法配置
        map_grid:       可选地图网格（用于 LOS 与路径规划）
        jammed_mask:    可选布尔数组 [n_def]，True 表示该防守方被 EW 干扰

    返回：{防守方名称: 进攻方对象或 None}

    回退保护:
        - 若拍卖不收敛，先尝试 3x 迭代次数重试
        - 若仍不收敛，降级为最近邻贪心分配，保证 30+ 无人机不崩溃
    """

    if not defenders or not attackers:
        reset_assignment_history()
        return {d.name: None for d in defenders}

    cfg = config or ImprovedAuctionConfig()

    utility = _build_cma_enhanced_utility(defenders, attackers, cfg, map_grid=map_grid, jammed_mask=jammed_mask)

    assignment: Dict[str, Optional[Any]] = {d.name: None for d in defenders}
    try:
        rows, cols = _match_indices(utility, cfg)
        for row, col in zip(rows, cols):
            assignment[defenders[row].name] = attackers[col]
    except RuntimeError:
        # 两次拍卖均失败 → 降级为最近邻贪心
        assignment = _nearest_neighbor_assignment(defenders, attackers)

    _remember_assignment(assignment)
    return assignment


def _match_indices(utility: np.ndarray, cfg: ImprovedAuctionConfig) -> Tuple[np.ndarray, np.ndarray]:
    """返回 (防守机下标, 任务下标)。两种求解器均匹配较小一方的全部成员。"""
    if cfg.solver == "exact":
        # 矩形线性分配可直接处理数量悬殊的两侧，不需要为空任务竞价。
        return linear_sum_assignment(utility, maximize=True)
    rows, cols = utility.shape
    if rows >= cols:
        return _solve_with_fallback(utility, cfg).task_to_agent, np.arange(cols)
    return np.arange(rows), _solve_with_fallback(utility.T, cfg).task_to_agent


def _solve_with_fallback(utility: np.ndarray, cfg: ImprovedAuctionConfig) -> AssignmentResult:
    """带一级重试的拍卖求解：不收敛时用 3x 迭代再试一次。"""
    solver = ImprovedAuctionSolver(cfg)
    try:
        return solver.solve(utility)
    except RuntimeError as exc:
        if "did not converge" not in str(exc):
            raise
        # 重试：放宽迭代上限为原来的 3 倍
        from dataclasses import replace
        retry_cfg = replace(cfg, max_iterations_per_phase=cfg.max_iterations_per_phase * 3)
        retry_solver = ImprovedAuctionSolver(retry_cfg)
        return retry_solver.solve(utility)


def _nearest_neighbor_assignment(
    defenders: List[Any],
    attackers: List[Any],
) -> Dict[str, Optional[Any]]:
    """最近邻贪心分配 —— 拍卖完全失败时的最终回退。

    按防守方顺序，每人贪心地选择距离最近且尚未被分配的进攻方。
    """
    assignment: Dict[str, Optional[Any]] = {d.name: None for d in defenders}
    if not attackers:
        return assignment

    defender_positions = np.zeros((len(defenders), 3), dtype=np.float64)
    for i, d in enumerate(defenders):
        pos = getattr(d, "position", [0.0, 0.0, 0.0])
        defender_positions[i] = np.asarray(pos[:3], dtype=np.float64)

    attacker_positions = np.zeros((len(attackers), 3), dtype=np.float64)
    for j, a in enumerate(attackers):
        pos = getattr(a, "position", [0.0, 0.0, 0.0])
        attacker_positions[j] = np.asarray(pos[:3], dtype=np.float64)

    remaining = set(range(len(attackers)))
    for i, defender in enumerate(defenders):
        if not remaining:
            break
        best_j = min(remaining, key=lambda j: float(
            np.linalg.norm(defender_positions[i] - attacker_positions[j])
        ))
        assignment[defender.name] = attackers[best_j]
        remaining.discard(best_j)

    return assignment


_LAST_TARGET_BY_DEFENDER: Dict[str, str] = {}


def reset_assignment_history() -> None:
    """清除上一局的目标偏好，避免同名机体继承粘性加分。"""
    _LAST_TARGET_BY_DEFENDER.clear()


def _remember_assignment(assignment: Dict[str, Optional[Any]]) -> None:
    """缓存上一帧分配结果，用于抑制频繁切换目标。"""
    next_mapping: Dict[str, str] = {}
    for defender_name, attacker in assignment.items():
        if attacker is not None:
            next_mapping[defender_name] = str(getattr(attacker, "name", ""))
    _LAST_TARGET_BY_DEFENDER.clear()
    _LAST_TARGET_BY_DEFENDER.update(next_mapping)


def _resolve_geo_position(entity: Any) -> Tuple[float, float, float]:
    """提取经纬度与高度坐标，返回 (lat, lon, alt)。"""
    if hasattr(entity, "geo_position"):
        geo = getattr(entity, "geo_position")
    else:
        geo = getattr(entity, "position", None)
    if geo is None:
        raise ValueError("geo position not found on entity")
    if len(geo) < 2:
        raise ValueError("geo position must contain at least lat and lon")
    lat = float(geo[0])
    lon = float(geo[1])
    alt = float(geo[2]) if len(geo) > 2 else 0.0
    return lat, lon, alt


def _resolve_position(entity: Any, cfg: ImprovedAuctionConfig) -> np.ndarray:
    """Resolve entity position into local 3D meters."""
    if cfg.use_geographic_coords:
        if _geo_to_local_enu is None:
            raise ImportError("未找到 utils.geometry.geodetic_to_local_enu")
        lat, lon, alt = _resolve_geo_position(entity)
        local = _geo_to_local_enu(
            lat,
            lon,
            alt,
            cfg.geo_origin_lat,
            cfg.geo_origin_lon,
            cfg.geo_origin_alt,
        )
        return np.asarray(local, dtype=np.float64)

    position = np.asarray(getattr(entity, "position", [0.0, 0.0, 0.0]), dtype=np.float64)
    if position.size >= 3:
        return position[:3]
    if position.size == 2:
        return np.asarray([position[0], position[1], 0.0], dtype=np.float64)
    if position.size == 1:
        return np.asarray([position[0], 0.0, 0.0], dtype=np.float64)
    return np.asarray([0.0, 0.0, 0.0], dtype=np.float64)


def _build_positions(entities: List[Any], cfg: ImprovedAuctionConfig) -> np.ndarray:
    if not entities:
        return np.zeros((0, 3), dtype=np.float64)
    positions = np.vstack([_resolve_position(entity, cfg) for entity in entities])
    if cfg.position_noise_std > 0:
        noise = np.random.normal(0.0, cfg.position_noise_std, size=positions.shape)
        positions = positions + noise
    return positions


def _build_velocities(entities: List[Any]) -> np.ndarray:
    if not entities:
        return np.zeros((0, 3), dtype=np.float64)
    velocities = []
    for entity in entities:
        vel = np.asarray(getattr(entity, "velocity", [0.0, 0.0, 0.0]), dtype=np.float64)
        if vel.size >= 3:
            velocities.append(vel[:3])
        elif vel.size == 2:
            velocities.append(np.asarray([vel[0], vel[1], 0.0], dtype=np.float64))
        elif vel.size == 1:
            velocities.append(np.asarray([vel[0], 0.0, 0.0], dtype=np.float64))
        else:
            velocities.append(np.asarray([0.0, 0.0, 0.0], dtype=np.float64))
    return np.vstack(velocities)


def _pairwise_distance_matrix(
    defender_positions: np.ndarray,
    attacker_positions: np.ndarray,
    height_weight: float,
) -> np.ndarray:
    if defender_positions.size == 0 or attacker_positions.size == 0:
        return np.zeros((defender_positions.shape[0], attacker_positions.shape[0]), dtype=np.float64)
    diffs = attacker_positions[None, :, :] - defender_positions[:, None, :]
    diffs[:, :, 2] = diffs[:, :, 2] * abs(height_weight)
    return np.linalg.norm(diffs, axis=2)


def _pairwise_closing_rate_matrix(
    defender_positions: np.ndarray,
    attacker_positions: np.ndarray,
    defender_velocities: np.ndarray,
    attacker_velocities: np.ndarray,
) -> np.ndarray:
    if defender_positions.size == 0 or attacker_positions.size == 0:
        return np.zeros((defender_positions.shape[0], attacker_positions.shape[0]), dtype=np.float64)
    rel_pos = attacker_positions[None, :, :] - defender_positions[:, None, :]
    rel_vel = attacker_velocities[None, :, :] - defender_velocities[:, None, :]
    dist = np.linalg.norm(rel_pos, axis=2)
    closing = -np.sum(rel_pos * rel_vel, axis=2) / (dist + 1e-6)
    return closing


def _relative_speed_score(closing_rate: np.ndarray, ref_speed: float) -> np.ndarray:
    if ref_speed <= 0:
        return np.zeros_like(closing_rate)
    return np.clip(closing_rate / ref_speed, 0.0, 1.0)


def _build_spatial_index(positions: np.ndarray, cell_size: float) -> Optional[Dict[Tuple[int, int], List[int]]]:
    if positions.size == 0 or cell_size <= 0:
        return None
    cells: Dict[Tuple[int, int], List[int]] = {}
    coords = np.floor(positions[:, :2] / cell_size).astype(np.int64)
    for idx, (cx, cy) in enumerate(coords):
        key = (int(cx), int(cy))
        cells.setdefault(key, []).append(idx)
    return cells


def _query_spatial_index(
    cells: Optional[Dict[Tuple[int, int], List[int]]],
    position: np.ndarray,
    cell_size: float,
    radius: float,
) -> List[int]:
    if cells is None or cell_size <= 0 or radius <= 0:
        return []
    cx = int(math.floor(position[0] / cell_size))
    cy = int(math.floor(position[1] / cell_size))
    r = int(math.ceil(radius / cell_size))
    results: List[int] = []
    for dx in range(-r, r + 1):
        for dy in range(-r, r + 1):
            results.extend(cells.get((cx + dx, cy + dy), []))
    return results


def _line_of_sight(
    p1: np.ndarray,
    p2: np.ndarray,
    map_grid: Optional[Any],
    height_margin: float,
) -> bool:
    if map_grid is None:
        return True
    if hasattr(map_grid, "max_height_along_line"):
        max_h = float(map_grid.max_height_along_line(tuple(p1), tuple(p2)))
        if max_h <= 0.0:
            return True
        min_z = min(float(p1[2]), float(p2[2]))
        return min_z > max_h + height_margin
    try:
        from algorithms.cbs_pathplan import line_of_sight_world
    except Exception:
        line_of_sight_world = None
    if line_of_sight_world is None:
        return True
    return bool(line_of_sight_world(tuple(p1), tuple(p2), map_grid))


def _weighted_distance(pos_a: np.ndarray, pos_b: np.ndarray, height_weight: float) -> float:
    delta = pos_a - pos_b
    dz = delta[2] * abs(height_weight)
    return float(np.sqrt(delta[0] * delta[0] + delta[1] * delta[1] + dz * dz))


def _build_cma_enhanced_utility(
    defenders: List[Any],
    attackers: List[Any],
    cfg: ImprovedAuctionConfig,
    map_grid: Optional[Any] = None,
    jammed_mask: Optional[np.ndarray] = None,
) -> np.ndarray:
    """构建融合“提议-响应-选择”机制的效用矩阵。"""
    if cfg.use_geographic_coords and _geo_to_local_enu is None:
        raise ImportError("未找到 utils.geometry.geodetic_to_local_enu。")

    n_def = len(defenders)
    n_att = len(attackers)
    utility = np.zeros((n_def, n_att), dtype=np.float64)

    defender_positions = _build_positions(defenders, cfg)
    attacker_positions = _build_positions(attackers, cfg)
    defender_velocities = _build_velocities(defenders)
    attacker_velocities = _build_velocities(attackers)
    distance_matrix = _pairwise_distance_matrix(defender_positions, attacker_positions, cfg.height_weight)
    if cfg.enable_relative_speed:
        closing_rate_matrix = _pairwise_closing_rate_matrix(
            defender_positions, attacker_positions, defender_velocities, attacker_velocities
        )
        relative_score_matrix = _relative_speed_score(closing_rate_matrix, cfg.relative_speed_ref)
    else:
        relative_score_matrix = np.zeros_like(distance_matrix)

    if not n_def or not n_att:
        return utility
    # Compute drone features once. Columns correspond to tasks throughout.
    resources = np.array([_defender_resource_scores(d) for d in defenders])
    energy, health = resources.T
    availability = 1. - np.clip(.7*(1.-energy) + .3*(1.-health), 0., 1.)
    task = np.array([_attacker_scores(a, cfg.max_operational_distance, pos)
                     for a, pos in zip(attackers, attacker_positions)])
    proximity, speed, attack, hp = task.T
    urgency = np.clip(.35*proximity + .25*speed + .25*attack + .15*hp, 0., 1.)
    reach = cfg.max_operational_distance
    closeness = 1.-np.clip(distance_matrix/reach, 0., 1.) if reach > 0 else np.ones_like(distance_matrix)
    feasibility = np.clip(cfg.response_distance_weight*closeness
                          + cfg.response_energy_weight*energy[:, None]
                          + cfg.response_health_weight*health[:, None], 0., 1.)

    # Same square of spatial bins as _query_spatial_index, without visiting empty bins.
    radius = cfg.spatial_query_radius if cfg.spatial_query_radius > 0 else reach
    valid = np.ones_like(distance_matrix, dtype=bool)
    if cfg.enable_spatial_partition and cfg.spatial_cell_size > 0 and radius > 0:
        size = cfg.spatial_cell_size
        da = np.floor(defender_positions[:, :2]/size)
        db = np.floor(attacker_positions[:, :2]/size)
        valid = np.max(abs(da[:, None]-db[None, :]), axis=2) <= math.ceil(radius/size)
        valid[:, ~valid.any(axis=0)] = True

    links = _pairwise_distance_matrix(defender_positions, defender_positions,
                                      cfg.height_weight) <= 1.5*cfg.communication_range
    k = min(n_def, max(1, cfg.top_k_proposers))
    all_valid = valid.all()
    eligible = distance_matrix if all_valid else np.where(valid, distance_matrix, np.inf)
    # argpartition 只保证前 k 名的集合，首项未必最近。
    primary = eligible.argmin(axis=0)
    if k == n_def:
        reachable = links.any(axis=0)[:, None] if all_valid else links.T @ valid
        connected = valid & reachable
    else:
        top = np.argpartition(eligible, k-1, axis=0)[:k]
        adjacent = links[top]
        if not all_valid:
            # 某列有效候选不足 k 个时，不允许填充项参与连接。
            adjacent &= valid[top, np.arange(n_att)][:, :, None]
        connected = valid & adjacent.any(axis=0).T
    missing = np.flatnonzero(~connected.any(axis=0))
    connected[primary[missing], missing] = True
    responders = connected & (feasibility >= cfg.response_threshold)
    missing = np.flatnonzero(~responders.any(axis=0))
    responders[primary[missing], missing] = True
    feasibility[primary[missing], missing] = 0.

    # Masked column-wise softmax, same five features as _cma_attention_scores.
    defender_speed = np.clip(np.linalg.norm(defender_velocities, axis=1)/_MAX_SPEED_REF, 0., 1.)
    power = np.array([_ratio(getattr(d, "attack_power", 0.), _MAX_ATTACK_POWER_REF)
                      for d in defenders])
    logits = (closeness*proximity + defender_speed[:, None]*speed + health[:, None]*hp
              + power[:, None]*attack + availability[:, None]*urgency)
    logits /= math.sqrt(5)*max(cfg.attention_temperature, 1e-6)
    logits[~responders] = -np.inf
    weights = np.exp(logits - logits.max(axis=0))
    weights /= weights.sum(axis=0)
    response = np.where(responders, cfg.feasibility_weight*feasibility +
                        cfg.attention_weight*weights, -cfg.non_responder_penalty)
    if cfg.enable_los and map_grid is not None:
        if hasattr(map_grid, "pairwise_max_height"):
            roofs = map_grid.pairwise_max_height(defender_positions, attacker_positions)
            z = np.minimum(defender_positions[:, None, 2], attacker_positions[None, :, 2])
            response[(roofs > 0) & (z <= roofs+cfg.los_height_margin)] -= cfg.los_blocked_penalty
        else:
            for i, j in zip(*np.nonzero(valid)):
                if not _line_of_sight(defender_positions[i], attacker_positions[j],
                                      map_grid, cfg.los_height_margin):
                    response[i, j] -= cfg.los_blocked_penalty
    previous = np.array([_LAST_TARGET_BY_DEFENDER.get(str(getattr(d, "name", "")))
                         for d in defenders], dtype=object)[:, None]
    names = np.array([str(getattr(a, "name", "")) for a in attackers])
    switch = np.where(previous == names, cfg.sticky_assignment_bonus,
                      np.where(np.equal(previous, None), 0., -cfg.reassignment_penalty))
    utility = (-cfg.distance_weight*(distance_matrix/max(1e-9, reach))
               + cfg.relative_speed_weight*relative_score_matrix
               + cfg.load_balance_weight*availability[:, None] + cfg.urgency_weight*urgency)
    utility += response + switch
    utility[~valid] = -cfg.out_of_range_penalty
    if jammed_mask is not None and jammed_mask.any():
        utility[jammed_mask, :] = -cfg.out_of_range_penalty
    return utility


def _select_proposer(distance_row: np.ndarray, candidate_indices: List[int]) -> int:
    """保留旧接口兼容：选择最近一个提议者。"""
    if distance_row.size == 0:
        raise ValueError("defenders must be non-empty")
    if not candidate_indices:
        return int(np.argmin(distance_row))
    candidate_dist = distance_row[candidate_indices]
    return int(candidate_indices[int(np.argmin(candidate_dist))])


def _collect_candidates(
    proposer_distances: np.ndarray,
    communication_range: float,
    candidate_indices: List[int],
) -> List[int]:
    """收集提议者通信范围内的候选防守方（软边界 via sigmoid）。"""
    if proposer_distances.size == 0:
        return []
    # 硬截断先收窄候选集，再用 sigmoid 做二次过滤
    hard_radius = communication_range * 1.5
    if not candidate_indices:
        candidate_indices = np.flatnonzero(proposer_distances <= hard_radius).tolist()
    else:
        candidate_indices = [
            idx for idx in candidate_indices
            if proposer_distances[idx] <= hard_radius
        ]
    if not candidate_indices:
        return []
    return candidate_indices


def _comm_smooth_weight(dist: float, comm_range: float, soft_decay: float = 100.0) -> float:
    """通信范围 sigmoid 平滑权重：在边界附近渐变而非硬截断。

    w(dist) = 1 / (1 + exp((dist - range) / decay))
    当 dist ≪ range 时 w≈1；dist ≈ range 时 w≈0.5；dist ≫ range 时 w→0。
    """
    if comm_range <= 0:
        return 1.0
    if soft_decay <= 0:
        return 1.0 if dist <= comm_range else 0.0
    return float(1.0 / (1.0 + math.exp((dist - comm_range) / soft_decay)))



def _response_feasibility_scores(
    defenders: List[Any],
    distance_row: np.ndarray,
    cfg: ImprovedAuctionConfig,
    candidate_indices: List[int],
) -> List[float]:
    """按距离/电量/血量计算响应可行性分数。"""
    scores: List[float] = []

    for idx in candidate_indices:
        defender = defenders[idx]
        distance_score = _pair_distance_score(distance_row[idx], cfg.max_operational_distance)
        energy_score, health_score = _defender_resource_scores(defender)
        score = (
            cfg.response_distance_weight * distance_score
            + cfg.response_energy_weight * energy_score
            + cfg.response_health_weight * health_score
        )
        scores.append(float(np.clip(score, 0.0, 1.0)))

    return scores


def _cma_attention_scores(
    defenders: List[Any],
    attacker: Any,
    attacker_position: np.ndarray,
    responder_indices: List[int],
    cfg: ImprovedAuctionConfig,
    distance_row: np.ndarray,
) -> Dict[int, float]:
    """轻量注意力：Q 和 K 共享相同五维特征空间，点积匹配任务需求与防守能力。

    Q (任务需求): [closeness, speed, health, attack_power, urgency]
    K (防守能力): [closeness, speed, health, attack_power, availability]
    """
    if not responder_indices:
        return {}

    # --- 任务侧 Query（该进攻方的威胁特征）---
    task_closeness, task_speed, task_attack, task_health = _attacker_scores(
        attacker, cfg.max_operational_distance, attacker_position
    )
    urgency = _estimate_attacker_urgency(
        attacker, cfg.max_operational_distance, attacker_position
    )
    # Q: [离基地近度, 速度, 血量, 攻击力, 紧迫度]
    q = np.asarray(
        [task_closeness, task_speed, task_health, task_attack, urgency],
        dtype=np.float64,
    )

    logits: List[float] = []
    for idx in responder_indices:
        defender = defenders[idx]
        # --- 防守侧 Key（该防守方的执行能力，与 Q 同语义维度）---
        def_closeness = _pair_distance_score(distance_row[idx], cfg.max_operational_distance)
        def_speed = _ratio(_speed(defender), _MAX_SPEED_REF)
        def_health = _ratio(getattr(defender, "health", 0.0), _MAX_HEALTH_REF)
        def_attack = _ratio(getattr(defender, "attack_power", 0.0), _MAX_ATTACK_POWER_REF)
        availability = 1.0 - _estimate_defender_load(defender)
        # K: [距任务近度, 速度, 血量, 攻击力, 可用性]
        k = np.asarray(
            [def_closeness, def_speed, def_health, def_attack, availability],
            dtype=np.float64,
        )
        # Q·K / √d：标准 scaled dot-product attention
        score = float(np.dot(q, k) / np.sqrt(q.size))
        logits.append(score / max(cfg.attention_temperature, 1e-6))

    probs = _softmax(np.asarray(logits, dtype=np.float64))
    return {idx: float(p) for idx, p in zip(responder_indices, probs.tolist())}


def _estimate_attacker_urgency(
    attacker: Any,
    max_operational_distance: float = 1200.0,
    attacker_position: np.ndarray | None = None,
) -> float:
    """估计任务紧急度代理值，输出范围 [0, 1]。"""
    closeness, speed_score, attack_score, health_score = _attacker_scores(
        attacker, max_operational_distance, attacker_position
    )
    urgency = 0.35 * closeness + 0.25 * speed_score + 0.25 * attack_score + 0.15 * health_score
    return float(np.clip(urgency, 0.0, 1.0))


def _estimate_defender_load(defender: Any) -> float:
    """估计防守方当前负载，值越大表示越繁忙。"""
    battery_ratio, health_ratio = _defender_resource_scores(defender)
    load = 0.7 * (1.0 - battery_ratio) + 0.3 * (1.0 - health_ratio)
    return float(np.clip(load, 0.0, 1.0))


def _attacker_scores(
    attacker: Any,
    max_operational_distance: float,
    attacker_position: np.ndarray | None = None,
) -> tuple[float, float, float, float]:
    """提取任务端归一化特征：接近基地、速度、攻击力、血量。"""
    if attacker_position is None:
        attacker_position = np.asarray(
            getattr(attacker, "position", [0.0, 0.0, 0.0]), dtype=np.float64
        )
    closeness = 1.0 - _ratio(_norm_to_base_position(attacker_position), max_operational_distance)
    speed_score = _ratio(_speed(attacker), _MAX_SPEED_REF)
    attack_score = _ratio(getattr(attacker, "attack_power", 0.0), _MAX_ATTACK_POWER_REF)
    health_score = _ratio(getattr(attacker, "health", 0.0), _MAX_HEALTH_REF)
    return closeness, speed_score, attack_score, health_score


def _defender_resource_scores(defender: Any) -> tuple[float, float]:
    """提取防守端归一化资源特征：电量、血量。"""
    energy_score = _ratio(getattr(defender, "battery", 0.0), _MAX_BATTERY_REF)
    health_score = _ratio(getattr(defender, "health", 0.0), _MAX_HEALTH_REF)
    return energy_score, health_score


def _pair_distance_score(distance: float, max_operational_distance: float) -> float:
    """将防守方与任务的距离映射为 [0, 1] 可行性分数。"""
    return 1.0 - _ratio(distance, max_operational_distance)


def _speed(drone: Any) -> float:
    """计算无人机速度模长。"""
    velocity = np.asarray(getattr(drone, "velocity", [0.0, 0.0, 0.0]), dtype=np.float64)
    return float(np.linalg.norm(velocity))


def _norm_to_base_position(position: np.ndarray) -> float:
    """计算坐标相对基地(原点)的距离。"""
    return float(np.linalg.norm(position))


def _norm_to_base(drone: Any) -> float:
    """计算无人机相对基地(原点)的距离。"""
    position = np.asarray(getattr(drone, "position", [0.0, 0.0, 0.0]), dtype=np.float64)
    return _norm_to_base_position(position)


def _ratio(value: float, max_value: float) -> float:
    """将值归一化到 [0, 1]，并处理零分母。"""
    if max_value <= 0:
        return 0.0
    return float(min(max(value / max_value, 0.), 1.))


def _softmax(x: np.ndarray) -> np.ndarray:
    """数值稳定版 softmax。"""
    x = x - np.max(x)
    ex = np.exp(x)
    denom = np.sum(ex)
    if denom <= 0:
        return np.full_like(ex, 1.0 / max(ex.size, 1))
    return ex / denom
