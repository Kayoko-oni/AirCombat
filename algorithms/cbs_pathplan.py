"""CBS（Conflict-Based Search）多机路径规划。

cbs_velocity_window 为高度场模式的三维短时冲突求解器。
以下说明针对兼容模式的二维路径与时间表接口。

相对旧实现的关键变化（公开函数签名保持兼容）：
- 低层采用安全区间搜索（SIPP），把等待展开成逐 tick 路径。
- 冲突检测同时覆盖顶点冲突与交换（边）冲突。
- 停在目标格的 agent 不再被加约束：改由移动的一方绕行，并把它转成静态障碍，
  避免旧版"给已停在终点的 agent 加约束 -> 永远不可满足 -> 死循环"。
- t=0 的同格起点不视为冲突。本仿真不判同阵营伤害，补充防守方也从同一基地出生。
- 超时返回无冲突的子集（其余给 []），不再整批丢弃。
- 目标格去重：多架追到同一格时，重复者改用附近空闲格，避免抢同一个终点。
- 超过 max_agents 时只规划前 max_agents 架，其余返回 []，由调用方退化处理。
- 两个入口：`cbs_plan_paths` 返回平滑后的几何路径（可视化/旧调用方）；
  `cbs_plan_schedules` 返回原始 tick 轨迹 `(points, times)`，供 PathFollower 执行。

坐标与时间：只在 XY 上规划；一步 = 一次移动或原地等待，代价 1。低层用加权 Chebyshev
启发式（_H_WEIGHT=1.5）。高层允许快速可行解，不保证全局最优。
返回路径是折线，最后停留由调用方/执行器保证。
z 取目标高度，目标高度为 0 时取起点高度；若飞行高度需要参与避障，应另做 2.5D。
"""

import heapq
import time
from typing import Any, Dict, List, Optional, Sequence, Set, Tuple

from utils.logger import get_logger

LOGGER = get_logger(__name__)

_VERTEX = 0          # (agent, 0, gx, gy, t0, t1): t0<=t<=t1 期间禁止进入
_EDGE = 1            # (agent, 1, x1, y1, x2, y2, t): t 步禁止走这条边
_INF_T = 1 << 30
_DIAG_EPS = 0.001    # 同代价路径中偏好少走对角，避免贴着邻车道的无人机切来切去
_H_WEIGHT = 1.5      # 加权 A*：牺牲少量最优性换实时性（1.0 为严格 A*）
# 对角优先，路径更直；最后一项是原地等待
_OFFSETS = ((-1, -1), (1, -1), (-1, 1), (1, 1),
            (-1, 0), (1, 0), (0, -1), (0, 1), (0, 0))

Cell = Tuple[int, int]


def _extract_positions(item: Any) -> Optional[Tuple[Tuple[float, float, float], Tuple[float, float, float]]]:
    """从输入项中提取 (start_world, goal_world)，兼容二元组与带 .position/.target 的对象。"""
    def to_pos(v) -> Optional[Tuple[float, float, float]]:
        if hasattr(v, "position"):
            v = v.position
        if isinstance(v, (list, tuple)) and len(v) >= 2:
            z = v[2] if len(v) > 2 else 0.0
            return float(v[0]), float(v[1]), float(z)
        return None

    if isinstance(item, (list, tuple)) and len(item) == 2:
        s = to_pos(item[0])
        g = to_pos(item[1])
        return (s, g) if s is not None and g is not None else None

    if hasattr(item, "position"):
        s = to_pos(item)
        tgt = getattr(item, "target", None)
        g = to_pos(tgt) if tgt is not None else None
        return (s, g) if s is not None and g is not None else None
    return None


def _nearest_free(gx: int, gy: int, map_grid, max_radius: int = 5,
                  forbidden: Optional[Set[Cell]] = None,
                  ref: Optional[Cell] = None) -> Optional[Cell]:
    """在 max_radius（Chebyshev）邻域内找最近的空闲格；forbidden 中的格子不选。

    ref 用于距离相同时的次级排序（例如让去重后的目标靠近该机起点）。
    """
    forbidden = forbidden or set()
    if not map_grid.is_grid_occupied(gx, gy) and (gx, gy) not in forbidden:
        return gx, gy
    best: Optional[Cell] = None
    best_key = None
    w, h = map_grid.width, map_grid.height
    for dx in range(-max_radius, max_radius + 1):
        for dy in range(-max_radius, max_radius + 1):
            if dx == 0 and dy == 0:
                continue
            nx, ny = gx + dx, gy + dy
            if not (0 <= nx < w and 0 <= ny < h):
                continue
            if map_grid.is_grid_occupied(nx, ny) or (nx, ny) in forbidden:
                continue
            ref_dist = ((nx - ref[0]) ** 2 + (ny - ref[1]) ** 2) if ref is not None else 0
            key = (abs(dx) + abs(dy), ref_dist, nx, ny)
            if best_key is None or key < best_key:
                best_key, best = key, (nx, ny)
    return best


def _flat_occupancy(map_grid) -> Optional[bytes]:
    """把占位图缓存成扁平 bytes，热循环里用下标判断比方法/numpy 索引更快。"""
    flat = getattr(map_grid, "_occ_flat", None)
    if flat is not None:
        return flat
    grid = getattr(map_grid, "obstacle_grid", None)
    if grid is None:
        return None
    try:
        flat = grid.tobytes()
    except AttributeError:
        return None
    map_grid._occ_flat = flat
    return flat


def _a_star_cells(start: Cell, goal: Cell, map_grid, time_limit_s: float = 0.05,
                  *, metric=False, weight=1.) -> Optional[List[Cell]]:
    """无时间约束的单机 A*。CBS 以步数计价，水平绕行以实际距离计价。"""
    deadline = time.perf_counter() + time_limit_s
    w, h = map_grid.width, map_grid.height
    if any(not (0 <= x < w and 0 <= y < h) for x, y in (start, goal)):
        return None
    # 高度层外沿多一格实墙，扩展时无需反复计算坐标和边界。
    # 兼容仅提供 is_grid_occupied 的自定义网格，不为它们展开整张地图。
    walls = getattr(map_grid, "_bordered", None)
    stride = h+2
    if walls is None:
        flat = _flat_occupancy(map_grid)
        is_wall = map_grid.is_grid_occupied if flat is None else lambda x, y: flat[x*h+y]
        if is_wall(*goal):
            return None
    first = (start[0]+1)*stride + start[1]+1
    tx, ty = goal[0]+1, goal[1]+1
    last = tx*stride + ty
    if walls is not None and (walls[first] or walls[last]):
        return None

    # corner 为对角移动时两相邻正交格的偏移，防止穿过建筑拐角。
    offsets = [(dx*stride+dy, dy if dx and dy else 0, 2**.5 if metric and dx and dy else 1)
               for dx, dy in _OFFSETS[:-1]]
    openq = [(0., 0, first)]
    best = {first: 0}
    came = {}
    pops = 0
    while openq:
        pops += 1
        if (pops & 15) == 0 and time.perf_counter() >= deadline:
            return None
        _, neg_g, cell = heapq.heappop(openq)
        if cell == last:
            path = [goal]
            while cell != first:
                cell = came[cell]
                x, y = divmod(cell, stride)
                path.append((x-1, y-1))
            path.reverse()
            return path
        g = -neg_g
        if g > best[cell]:
            continue
        best[cell] = -1  # 边权均为正，同一格只扩展一次
        for step, corner, cost in offsets:
            dst = cell+step
            ng = g+cost
            if ng >= best.get(dst, _INF_T):
                continue
            if walls is not None:
                if walls[dst] or (corner and (walls[cell+corner] or walls[dst-corner])):
                    continue
                x, y = divmod(dst, stride)
            else:
                x, y = divmod(dst, stride)
                if not (1 <= x <= w and 1 <= y <= h) or is_wall(x-1, y-1):
                    continue
                if corner and (is_wall(cell//stride-1, y-1) or is_wall(x-1, y-corner-1)):
                    continue
            best[dst] = ng
            came[dst] = cell
            a, b = abs(tx-x), abs(ty-y)
            if metric:
                # 八方向距离下界。weight=1 保持精确，限时绕行可加权。
                diagonal = 2**.5-1
                heuristic = weight*(a+diagonal*b if a >= b else b+diagonal*a)
            else:
                heuristic = _H_WEIGHT*max(a, b) + (_DIAG_EPS if corner else 0)
            heapq.heappush(openq, (ng+heuristic, -ng, dst))
    return None


def _safe_intervals(vertex_blocks):
    """按格子合并闭区间禁令，返回补集。缺省格始终可用。"""
    blocked = {}
    for x, y, lo, hi in vertex_blocks:
        blocked.setdefault((x, y), []).append((lo, hi))
    result = {}
    for cell, spans in blocked.items():
        free = []
        first = 0
        for lo, hi in sorted(spans):
            if first < lo:
                free.append((first, lo - 1))
            first = max(first, hi + 1)
        if first <= _INF_T:
            free.append((first, _INF_T))
        result[cell] = free
    return result


def _a_star_on_grid(start: Cell, goal: Cell, map_grid,
                    vertex_blocks: Sequence[Tuple[int, int, int, int]] = (),
                    edge_blocks: Sequence[Tuple[int, int, int, int, int]] = (),
                    time_limit_s: float = 0.05,
                    horizon: Optional[int] = None) -> Optional[List[Cell]]:
    """SIPP：同一安全区间内，早到可通过等待覆盖晚到。边约束按出发时刻计。"""
    if not vertex_blocks and not edge_blocks and horizon is None:
        return _a_star_cells(start, goal, map_grid, time_limit_s)

    deadline = time.perf_counter() + time_limit_s
    w, h = map_grid.width, map_grid.height
    flat = _flat_occupancy(map_grid)
    if flat is None:
        wall = map_grid.is_grid_occupied
    else:
        def wall(x, y):
            return flat[x * h + y]

    intervals = _safe_intervals(vertex_blocks)
    always = ((0, _INF_T),)
    initial = intervals.get(start, always)
    final = intervals.get(goal, always)
    if not initial or initial[0][0] or not final or final[-1][1] != _INF_T:
        return None
    edges = set(edge_blocks)
    if horizon is None:
        last = max((a if b >= _INF_T else b for _, _, a, b in vertex_blocks), default=0)
        last = max(last, max((e[-1] for e in edges), default=0))
        distance = max(abs(start[0]-goal[0]), abs(start[1]-goal[1]))
        horizon = min(4096, last + int(2 * _H_WEIGHT * distance) + 64)

    # 区间右端唯一标识该格的一个安全区间。父指针按实际时刻保存，允许重新打开。
    queue = [(0, 0, start, initial[0][1])]
    best = {(start, initial[0][1]): 0}
    parent = {}
    pops = 0
    while queue:
        if pops % 32 == 0 and time.perf_counter() > deadline:
            return None
        pops += 1
        _, neg_t, cell, end = heapq.heappop(queue)
        t = -neg_t
        if t != best[cell, end]:
            continue
        if cell == goal and end == _INF_T:
            path = [cell]
            while t:
                cell, prev = parent[cell, t]
                path.extend([cell] * (t - prev))
                t = prev
            path.reverse()
            return path

        x, y = cell
        latest = min(end + 1, horizon)
        for dx, dy in _OFFSETS[:-1]:
            nx, ny = x + dx, y + dy
            if not (0 <= nx < w and 0 <= ny < h) or wall(nx, ny):
                continue
            if dx and dy and (wall(nx, y) or wall(x, ny)):
                continue
            dest = (nx, ny)
            for lo, hi in intervals.get(dest, always):
                if lo > latest:
                    break
                arrival = max(t + 1, lo)
                limit = min(hi, latest, best.get((dest, hi), _INF_T) - 1)
                while arrival <= limit and (x, y, nx, ny, arrival - 1) in edges:
                    arrival += 1
                if arrival > limit:
                    continue
                best[dest, hi] = arrival
                parent[dest, arrival] = cell, t
                f = arrival + _H_WEIGHT * max(abs(nx-goal[0]), abs(ny-goal[1]))
                heapq.heappush(queue, (f + (_DIAG_EPS if dx and dy else 0), -arrival, dest, hi))
    return None


def _iter_conflicts(paths: Sequence[Sequence[Cell]]):
    """按时间顺序产出所有冲突：(kind, a, b, cell_a, cell_b, t)。

    t=0 的同格起点不算冲突（同阵营集结/同基地出生）。
    """
    n = len(paths)
    if n < 2:
        return
    t_max = max(len(p) for p in paths)
    for t in range(t_max):
        if t > 0:
            seen: Dict[Cell, int] = {}
            for i, p in enumerate(paths):
                c = p[t] if t < len(p) else p[-1]
                j = seen.get(c)
                if j is not None:
                    yield ("vertex", j, i, c, c, t)
                else:
                    seen[c] = i
        if t + 1 >= t_max:
            continue
        # 只记录移动边，反向查找交换冲突，每拍 O(n)。
        moves = {}
        for i, path in enumerate(paths):
            if t + 1 >= len(path) or path[t] == path[t + 1]:
                continue
            a, b = path[t], path[t + 1]
            j = moves.get((b, a))
            if j is not None:
                yield ("edge", j, i, b, a, t)
            moves[a, b] = i


def _find_conflict(paths: Sequence[Sequence[Cell]]):
    return next(_iter_conflicts(paths), None)


def _conflicting_agents(paths: Sequence[Sequence[Cell]]) -> Set[int]:
    bad: Set[int] = set()
    for _, a, b, *_ in _iter_conflicts(paths):
        bad.add(a)
        bad.add(b)
    return bad


def _split_constraints(constraints: frozenset, agent: int):
    """把约束集拆成该 agent 的顶点块与边块，供低层 A* 使用。"""
    vertex_blocks = []
    edge_blocks = []
    for c in constraints:
        if c[0] != agent:
            continue
        if c[1] == _VERTEX:
            vertex_blocks.append(c[2:6])
        else:
            edge_blocks.append(c[2:7])
    return vertex_blocks, edge_blocks


def _branch(conflict, paths: Sequence[Sequence[Cell]]):
    """由冲突生成子约束：返回 [(agent, constraint), ...]。"""
    kind, a, b, ca, cb, t = conflict
    if kind == "vertex":
        a_goal = t >= len(paths[a]) - 1
        b_goal = t >= len(paths[b]) - 1
        if a_goal and b_goal:
            # 两架都停在同一个目标格：去重后不应出现，交给上层放弃该分支
            return []
        if a_goal:
            return [(b, (b, _VERTEX, ca[0], ca[1], t, _INF_T))]
        if b_goal:
            return [(a, (a, _VERTEX, ca[0], ca[1], t, _INF_T))]
        return [
            (a, (a, _VERTEX, ca[0], ca[1], t, t)),
            (b, (b, _VERTEX, cb[0], cb[1], t, t)),
        ]
    return [
        (a, (a, _EDGE, ca[0], ca[1], cb[0], cb[1], t)),
        (b, (b, _EDGE, cb[0], cb[1], ca[0], ca[1], t)),
    ]


def _bresenham_line(x0: int, y0: int, x1: int, y1: int):
    """Bresenham 整数直线，含两端。"""
    dx, dy = abs(x1 - x0), abs(y1 - y0)
    x, y = x0, y0
    sx = 1 if x1 > x0 else -1
    sy = 1 if y1 > y0 else -1
    if dy <= dx:
        err = dx // 2
        while x != x1:
            yield x, y
            x += sx
            err -= dy
            if err < 0:
                y += sy
                err += dx
        yield x1, y1
    else:
        err = dy // 2
        while y != y1:
            yield x, y
            y += sy
            err -= dx
            if err < 0:
                x += sx
                err += dy
        yield x1, y1


def _line_of_sight(a: Cell, b: Cell, map_grid) -> bool:
    """网格级视线检测；与 A* 一致，禁止对角切角穿墙。"""
    occupied = map_grid.is_grid_occupied
    prev = None
    for cell in _bresenham_line(a[0], a[1], b[0], b[1]):
        if occupied(cell[0], cell[1]):
            return False
        if prev is not None and prev[0] != cell[0] and prev[1] != cell[1]:
            if occupied(cell[0], prev[1]) or occupied(prev[0], cell[1]):
                return False
        prev = cell
    return True


def _smooth_grid_path(path: Sequence[Cell], map_grid) -> List[Cell]:
    """贪心可视线平滑：在不撞墙的前提下连接尽量远的点。"""
    if not path or len(path) <= 2:
        return list(path)
    new_path = [path[0]]
    i, n = 0, len(path)
    while i < n - 1:
        j = n - 1
        while j > i + 1 and not _line_of_sight(path[i], path[j], map_grid):
            j -= 1
        new_path.append(path[j])
        i = j
    return new_path


def _smooth_paths(paths: Sequence[Sequence[Cell]], map_grid) -> List[List[Cell]]:
    """平滑后重新检查冲突；平滑破坏了无冲突性就整体退回原路径。"""
    if not paths:
        return []
    if len(paths) == 1:
        return [_smooth_grid_path(paths[0], map_grid)]
    smoothed = [_smooth_grid_path(p, map_grid) for p in paths]
    if _find_conflict(smoothed) is None:
        return smoothed
    return [list(p) for p in paths]


def _paths_to_world(paths: Sequence[Optional[Sequence[Cell]]],
                    z_values: Sequence[float], map_grid) -> List[Optional[List[List[float]]]]:
    """网格路径 -> 世界坐标；None/空路径保留为 None。"""
    idx = [i for i, p in enumerate(paths) if p]
    if not idx:
        return [None] * len(paths)
    smoothed = _smooth_paths([paths[i] for i in idx], map_grid)
    result: List[Optional[List[List[float]]]] = [None] * len(paths)
    for i, path in zip(idx, smoothed):
        z = z_values[i]
        world_path = []
        for gx, gy in path:
            x, y = map_grid.grid_to_world(gx, gy)
            world_path.append([x, y, z])
        result[i] = world_path
    return result


def _separate_cells(cells: Sequence[Cell], map_grid, radius: int,
                    refs: Optional[Sequence[Cell]] = None) -> List[Cell]:
    """把重复的格子错开到附近空闲格。

    起点用它错开同基地出生的多架；终点用它避免多架抢同一个目标格。
    """
    used: Set[Cell] = set()
    result: List[Cell] = []
    for i, (gx, gy) in enumerate(cells):
        cell = (gx, gy)
        if cell in used:
            alt = _nearest_free(gx, gy, map_grid, max_radius=radius, forbidden=used,
                                ref=refs[i] if refs is not None else None)
            if alt is not None:
                LOGGER.debug("CBS: agent %d duplicate cell %s -> %s", i, cell, alt)
                cell = alt
            else:
                LOGGER.warning("CBS: duplicate cell %s has no nearby free cell", cell)
        used.add(cell)
        result.append(cell)
    return result


def _pad(paths: List, dropped: int) -> List:
    """为超过 max_agents 的 agent 补空路径，保持返回列表与输入对齐。"""
    if not paths:
        return []
    return list(paths) + [[] for _ in range(dropped)]


def _stagger_starts(paths, deadline):
    """按输入逆序尝试短暂错峰。只接受整组通过冲突检测的方案。"""
    accepted = []
    for path in reversed(paths):
        for delay in range(len(paths)):
            if time.perf_counter() >= deadline:
                return None
            candidate = (path[0],) * delay + path
            if all(_find_conflict((other, candidate)) is None for other in accepted):
                accepted.append(candidate)
                break
        else:
            return None
    return tuple(reversed(accepted))


class _Node:
    """CBS 约束树节点：约束集 + 当前各路路径 + 代价（路径步数之和）。"""

    __slots__ = ("constraints", "paths", "cost")

    def __init__(self, constraints: frozenset, paths: Tuple[Tuple[Cell, ...], ...]):
        self.constraints = constraints
        self.paths = paths
        self.cost = sum(len(p) for p in paths)

    def __lt__(self, other: "_Node") -> bool:
        return self.cost < other.cost


def _plan_grid(agents: List[Any], map_grid, max_agents: int,
               time_limit_ms: int):
    """CBS 核心求解：返回 (grid_paths, z_values, dropped)。

    grid_paths 与截断后的 agents 对齐；不可用/冲突的 agent 为 None。
    完全没有可用路径时返回 ([], [], dropped)。
    """
    if map_grid is None or not agents:
        return [], [], 0

    dropped = 0
    if len(agents) > max_agents:
        dropped = len(agents) - max_agents
        agents = agents[:max_agents]
    total = len(agents)

    # 1) 世界坐标 -> 网格；起点/终点落在障碍里时吸附到最近空闲格
    starts: List[Cell] = []
    goals: List[Cell] = []
    z_values: List[float] = []
    for item in agents:
        parsed = _extract_positions(item)
        if parsed is None:
            LOGGER.warning("CBS: cannot parse agent input, abort")
            return [], [], dropped
        s, g = parsed
        sgx, sgy = map_grid.world_to_grid(s[0], s[1])
        ggx, ggy = map_grid.world_to_grid(g[0], g[1])
        start = _nearest_free(sgx, sgy, map_grid, max_radius=3)
        goal = _nearest_free(ggx, ggy, map_grid, max_radius=5)
        if start is None or goal is None:
            LOGGER.warning("CBS: start/goal stuck in obstacle, abort")
            return [], [], dropped
        starts.append(start)
        goals.append(goal)
        z_values.append(g[2] if g[2] != 0.0 else s[2])

    # 2) 同格起点错开、同一目标格去重
    starts = _separate_cells(starts, map_grid, radius=3)
    goals = _separate_cells(goals, map_grid, radius=4, refs=starts)

    # 3) 初始解：每机独立 A*，按剩余预算分配时间
    t_begin = time.perf_counter()
    deadline = t_begin + time_limit_ms / 1000.0
    paths: List[Tuple[Cell, ...]] = []

    def _give_up():
        """初始解阶段来不及：已算出的路径里挑无冲突的子集返回。"""
        bad = _conflicting_agents(paths)
        result = [None if i in bad else paths[i] for i in range(len(paths))]
        result += [None] * (total - len(paths))
        return (result, z_values, dropped) if any(result) else ([], [], dropped)

    for i, (s, g) in enumerate(zip(starts, goals)):
        remaining = deadline - time.perf_counter()
        if remaining <= 0:
            return _give_up()
        per_agent = min(0.05, remaining / max(1, len(starts) - i))
        p = _a_star_on_grid(s, g, map_grid, time_limit_s=per_agent)
        if p is None:
            LOGGER.warning("CBS: no initial path for agent %d", i)
            return _give_up()
        paths.append(tuple(p))

    # 4) 高层 CBS：约束树 + 闭集
    root = _Node(frozenset(), tuple(paths))
    openq = [root]
    queued = {root.constraints}
    # 兄弟分支常共享某一架的全部约束。只缓存本轮成功路径。
    cache = {}
    nodes = 0
    stagger_at = 1 if time.perf_counter() > (t_begin + deadline) / 2 else 3 * total
    last = root
    solution = None
    while openq:
        if time.perf_counter() > deadline:
            break
        node = heapq.heappop(openq)
        nodes += 1

        last = node
        conflict = _find_conflict(node.paths)
        if conflict is None:
            solution = node.paths
            break

        # 多机争用同一通道会产生大量近似等价的分支。先给 CBS 若干次
        # 展开机会，再尝试一次有界错峰；失败后继续原约束树。
        if nodes == stagger_at and len(paths) >= 3:
            solution = _stagger_starts(root.paths, deadline)
            if solution is not None:
                break

        for agent, constraint in _branch(conflict, node.paths):
            if constraint in node.constraints:
                continue
            new_constraints = node.constraints | {constraint}
            if new_constraints in queued:
                continue
            remaining = deadline - time.perf_counter()
            if remaining <= 0:
                break
            local = frozenset(c for c in new_constraints if c[0] == agent)
            path = cache.get(local)
            if path is None:
                vblocks, eblocks = _split_constraints(local, agent)
                planned = _a_star_on_grid(starts[agent], goals[agent], map_grid,
                                          vblocks, eblocks, time_limit_s=min(0.05, remaining))
                if planned is None:
                    continue
                path = cache[local] = tuple(planned)
            new_paths = list(node.paths)
            new_paths[agent] = path
            queued.add(new_constraints)
            heapq.heappush(openq, _Node(new_constraints, tuple(new_paths)))

    elapsed_ms = (time.perf_counter() - t_begin) * 1000.0

    if solution is not None:
        if _find_conflict(solution) is not None:  # 兜底：不应发生
            LOGGER.error("CBS: internal conflict validation failed")
            return [], [], dropped
        LOGGER.debug("CBS solved: agents=%d nodes=%d cost=%d elapsed=%.1fms",
                     len(solution), nodes, sum(len(p) for p in solution), elapsed_ms)
        return list(solution), z_values, dropped

    LOGGER.debug("CBS timeout/unsolved: agents=%d nodes=%d elapsed=%.1fms",
                 len(paths), nodes, elapsed_ms)
    bad = _conflicting_agents(last.paths)
    result = [None if i in bad else last.paths[i] for i in range(len(last.paths))]
    result += [None] * (total - len(result))
    return (result, z_values, dropped) if any(result) else ([], [], dropped)


def _velocity_conflict(p, v, q, w, horizon, radius):
    """Test the closest point of two simultaneous 3D line segments."""
    x, y, z = p[0]-q[0], p[1]-q[1], p[2]-q[2]
    u, s, r = v[0]-w[0], v[1]-w[1], v[2]-w[2]
    t = min(horizon, max(0., -(x*u+y*s+z*r)/max(1e-12, u*u+s*s+r*r)))
    return (x+t*u)**2 + (y+t*s)**2 + (z+t*r)**2 < radius**2


def _velocity_options(v, cap, radius, horizon):
    """Velocity primitives in increasing cost order, shared by both local solvers."""
    from math import dist, hypot
    x, y, z = v
    norm = hypot(x, y)
    speed = hypot(norm, z)
    if cap <= 0. or speed < 1e-8:
        return [(0., (0., 0., 0.))]
    u, w = (y/norm, -x/norm) if norm > 1e-6 else (1., 0.)
    options = [v, (x*.65, y*.65, z*.65), (0., 0., 0.)]
    for side in (1., -1.):
        # Do not turn a small terminal correction into a full sidestep.
        offset = side*min(speed, cap*.6, 1.25*radius/horizon)
        options.extend(((x+u*offset, y+w*offset, z), (x, y, z+offset)))
    moves = []
    for option in options:
        scale = min(1., cap/max(1e-8, hypot(*option)))
        vel = tuple(f*scale for f in option)
        moves.append((dist(vel, v)**2, vel))
    return sorted(moves, key=lambda pair: pair[0])


def crossing_schedule(positions, goals, caps, space, radius, dt, climb_rate, deadline):
    """Reserve a synchronized bypass for a dense group of straight, intersecting legs.

    All agents advance by the same fraction of a leg. Test the continuous
    closest approach on every chord, including the last approach to the goals.
    """
    import numpy as np
    if len(positions) < 2 or np.any(caps <= 0):
        return None
    i, j = np.triu_indices(len(positions), 1)
    delta = goals-positions
    start = positions[i]-positions[j]
    finish = goals[i]-goals[j]
    margin = radius+1e-5
    gaps = np.minimum(np.einsum('ij,ij->i', start, start), np.einsum('ij,ij->i', finish, finish))
    gap = gaps.min()
    if gap < margin**2:
        return None
    # The initial width is the estimated offset needed at the midpoint.
    side = np.column_stack((delta[:, 1], -delta[:, 0], np.zeros(len(delta))))
    angle = np.linspace(0., np.pi, 13)[:, None, None]
    base = positions + (.5-.5*np.cos(angle))*delta
    narrow = .5*margin/np.sqrt(gap)+.015
    offsets = [width*side for width in (narrow, -narrow, .5, .65)]
    # Alternate nearby headings above and below the crossing. A wider
    # gap within each layer allows a shorter lateral detour. Retain the
    # flat alternatives when headroom or climb rate is insufficient.
    if narrow > .15 and len(positions) >= 10:
        layers = min(4, max(2, round(len(positions)/8)))
        order = np.argsort(np.arctan2(delta[:, 1], delta[:, 0]))
        level = np.empty(len(order), dtype=int)
        level[order] = np.arange(len(order)) % layers
        within = gaps[level[i] == level[j]].min()
        offset = (.5*margin/np.sqrt(within)+.015)*side
        offset[:, 2] = (level-.5*(layers-1))*margin*1.08
        # Peak vertical speed on z = 4*t*(1-t)*offset is bounded by four
        # times the offset divided by flight time at constant forward speed.
        duration = np.linalg.norm(delta, axis=1)/caps
        can_climb = not climb_rate or np.all(4*abs(offset[:, 2]) <= duration*climb_rate)
        if can_climb and np.linalg.norm(offset) < np.linalg.norm(offsets[0]):
            offsets.insert(0, offset)
    # With tight starting gaps, separate earlier and merge later. Otherwise
    # the parabolic profile shortens the bypass and reduces entry yaw.
    arc = np.sin(angle)
    if gap >= (1.2*margin)**2:
        arc *= arc
    for offset in offsets:
        if time.perf_counter() >= deadline:
            return None
        points = base+arc*offset
        points[-1] = goals
        rel = points[:, i]-points[:, j]
        v = np.diff(rel, axis=0)
        p = rel[:-1]
        t = np.clip(-np.einsum('kij,kij->ki', p, v) /
                    np.maximum(1e-12, np.einsum('kij,kij->ki', v, v)), 0., 1.)
        d = p + t[:, :, None]*v
        if np.any(np.einsum('kij,kij->ki', d, d) < margin**2):
            continue
        if not space.clear_batch(points, deadline):
            continue
        legs = np.diff(points, axis=0)
        seconds = np.linalg.norm(legs, axis=2)/caps
        if climb_rate:
            seconds = np.maximum(seconds, np.abs(legs[:, :, 2])/climb_rate)
        ticks = np.maximum(1, np.ceil(seconds.max(axis=1)/dt).astype(int))
        return points[1:], ticks
    return None


def reserve_velocity_window(positions, preferred, caps, space, radius, horizon, deadline):
    """Prioritized fallback. Reserve holds first so any partial plan is safe.

    Each committed move clears both earlier trajectories and the remaining
    start points. Keep a stable priority to avoid alternating at an intersection.
    """
    zero = (0., 0., 0.)
    result = [zero] * len(positions)
    for i, (p, v, cap) in enumerate(zip(positions, preferred, caps)):
        if time.perf_counter() >= deadline:
            break
        for _, speed in _velocity_options(v, cap, radius, horizon):
            if speed == zero:
                break
            if any(_velocity_conflict(p, speed, q, result[j], horizon, radius)
                   for j, q in enumerate(positions) if i != j):
                continue
            end = tuple(a+b*horizon for a, b in zip(p, speed))
            if space.clear(p, end):
                result[i] = speed
                break
    return result


def cbs_velocity_window(positions, preferred, caps, space, radius, horizon, deadline):
    """Bounded CBS over constant-velocity primitives for one local conflict group.

    Child constraints exclude one agent's current primitive, so low-level
    replanning just advances to its next least-cost permitted velocity. The
    first solved node minimizes summed squared deviation over this finite menu.
    No claim of optimality outside this window. None means use local steering.
    """
    menus = []
    for p, v, cap in zip(positions, preferred, caps):
        if time.perf_counter() >= deadline:
            return None
        menu = []
        for cost, vel in _velocity_options(v, cap, radius, horizon):
            end = tuple(a+b*horizon for a, b in zip(p, vel))
            if space.clear(p, end):
                menu.append((cost, vel))
        if not menu:
            return None
        menus.append(menu)

    root = (0,)*len(menus)
    queue = [(sum(m[0][0] for m in menus), root)]
    seen = {root}
    while queue and len(seen) <= 64 and time.perf_counter() < deadline:
        _, node = heapq.heappop(queue)
        speed = [m[k][1] for m, k in zip(menus, node)]
        conflict = next(((i, j) for i in range(len(node)) for j in range(i)
                         if _velocity_conflict(positions[i], speed[i], positions[j],
                                               speed[j], horizon, radius)), None)
        if conflict is None:
            return speed
        for i in conflict:
            if node[i]+1 >= len(menus[i]):
                continue
            child = node[:i]+(node[i]+1,)+node[i+1:]
            if child not in seen:
                seen.add(child)
                heapq.heappush(queue, (sum(m[k][0] for m, k in zip(menus, child)), child))
    return None


def cbs_plan_paths(agents: List[Any], map_grid=None, max_agents: int = 6,
                   time_limit_ms: int = 200) -> List[List[List[float]]]:
    """CBS 主入口（几何路径）：返回平滑后的世界坐标路径，失败项为 []。"""
    grid_paths, z_values, dropped = _plan_grid(agents, map_grid, max_agents, time_limit_ms)
    if not grid_paths:
        return []
    world = _paths_to_world(grid_paths, z_values, map_grid)
    return _pad([p if p else [] for p in world], dropped)


def cbs_plan_schedules(agents: List[Any], map_grid=None, max_agents: int = 6,
                       time_limit_ms: int = 200,
                       tick_seconds: float = 0.5):
    """CBS 主入口（带时间戳）：返回 [(points, times), ...]，供路径执行器使用。

    points 为原始网格路径（不裁剪、不平滑），一个点对应一个 tick；
    times[i] = i * tick_seconds；None/[] 表示该机没有可用路径。
    """
    grid_paths, z_values, dropped = _plan_grid(agents, map_grid, max_agents, time_limit_ms)
    if not grid_paths:
        return []
    tick = max(1e-3, float(tick_seconds))
    result = []
    for path, z in zip(grid_paths, z_values):
        if not path:
            result.append(None)
            continue
        points = []
        for gx, gy in path:
            x, y = map_grid.grid_to_world(gx, gy)
            points.append([x, y, z])
        result.append((points, [i * tick for i in range(len(points))]))
    return _pad(result, dropped)

def line_of_sight_world(p1: Tuple[float, float, float], p2: Tuple[float, float, float],
                        map_grid) -> bool:
    """世界坐标层面（XY 投影）的视线检测。"""
    a = map_grid.world_to_grid(p1[0], p1[1])
    b = map_grid.world_to_grid(p2[0], p2[1])
    return _line_of_sight(a, b, map_grid)


def a_star_plan_world(start_world, goal_world, map_grid, max_time_ms: int = 50):
    """单机 A*：世界坐标进、世界坐标出；失败返回 []。"""
    if map_grid is None:
        return []
    sgx, sgy = map_grid.world_to_grid(start_world[0], start_world[1])
    ggx, ggy = map_grid.world_to_grid(goal_world[0], goal_world[1])
    start = _nearest_free(sgx, sgy, map_grid, max_radius=5)
    goal = _nearest_free(ggx, ggy, map_grid, max_radius=10)
    if start is None:
        LOGGER.warning("a_star_plan_world: start stuck in obstacle")
        return []
    if goal is None:
        LOGGER.warning("a_star_plan_world: goal stuck in obstacle")
        return []

    grid_path = _a_star_on_grid(start, goal, map_grid, time_limit_s=max_time_ms / 1000.0)
    if not grid_path:
        return []
    z = goal_world[2]
    world_path = []
    for gx, gy in _smooth_grid_path(grid_path, map_grid):
        x, y = map_grid.grid_to_world(gx, gy)
        world_path.append([x, y, z])
    return world_path
