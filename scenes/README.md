# scenes/

场景覆盖目录：`config.yaml` 的**增量补丁**（只写要改的键），可通过窗口顶部的城市、废墟、海岸 切换。切换时重新读取基础配置，城市默认使用 `config.yaml`。也可以用环境变量指定启动场景。

```bash
python main.py                              # 城市
AIRCOMBAT_SCENE=ruined python main.py        # 废墟
AIRCOMBAT_SCENE=coast python main.py         # 海岸
```

- 文件不存在会直接抛 `FileNotFoundError`（不静默回退）。
- 深合并：dict 逐键递归，其它类型覆盖。

## 必填键（S8b-4c 起校验，缺一即 ValueError）

```
scene.name
visual.background_backend
visual.background_asset
visual.background_extent
base.position
simulation.spawn_band
simulation.spawn_altitude
```

加载成功会打印一行横幅：

```
[Scene] name=ruined asset=Data/maps/city_ruined.glb extent=80 base=[-50, -10, 0] spawn_band=[250, 300, 280] spawn_altitude=[20, 60]
```

## display_only

`scene.display_only: true` 表示该场景只用于展示/特写：`eval_baseline` 会打印
`[eval] display-only scene: scores are not comparable to baseline`，并在 JSON 里写
`"display_only": true`——这类分数**不与基线比较**。

## 缩放与地面（S8b-4g）

- `scale_auto` 以**障碍格的世界 bbox** 为基准（不是 `extent/2`）：
  `base` 在 bbox 中心附近找空地，`spawn_rect` 沿 bbox 外 `margin~2*margin` 生成，
  雷达距离按 `min(hx,hy)` 的 0.15–0.45 倍。
- 地面尺寸跟随 `visual.background_extent`（`max(200, extent*1.25)`，且不超过地图尺寸），
  不再固定 1000×1000。

## coast（海岸展示）

```bash
AIRCOMBAT_SCENE=coast python main.py      # 或 eval_baseline（会打 display-only 警告）
```

- `scene.auto_base: false` → 基地保持 `base.position` 显式坐标（[-10,-50,5]），
  但 spawn_rect / 雷达距离 / 出生高度仍自动生成；
- `ground_mode: none` → 不画灰板，由模型自身的陆地/水面充当地面；
- `water: true` → 在 `water_level`（默认 0）加一块 `water_extent`（默认 extent*1.5）的水面，
  材质 defaultLit、颜色 (0.10, 0.35, 0.55, 0.85)。
- `ground_mode` 三态：`plane`（默认，画灰板）/ `model`（模型有地面则不画）/ `auto`（检测到地面才不画）。

## 地表放置（S8b-6a）

- `scene.surface_placement: true`：为 model 后端构建 20 m 地形栅格（`[Surface]` 日志），
  基地/雷达按"地表高度 + 法线 ≤30°"放置，无人机每帧被钳到 `地表 + 5 m` 以上；
- `scene.auto_alt: false`：保留场景里显式的 `simulation.spawn_altitude`（不自动推导）；
- city/ruined 不设 `surface_placement`，因此不会构建地形、行为不变。

## 地形封底（S8b-6b）

- `visual.terrain_skirt: true`：给开放地形壳补边界侧壁（下沿到 `water_level-2`），
  **纯渲染几何**，不加入 MapGrid、不参与体素化/仿真；日志 `[Terrain] skirt edges=N`。
- 仅 coast 使用；city/ruined 不设该开关，行为不变。

## 展示场景不需要超额防护（S9b-4）

ARD 进入防守方目标池、且计入编制后，展示场景不再需要 `base.health: 2000`
或 `ratio 1.4–2.0` 这类强防护覆盖；用与训练一致的 defense 默认值即可。
