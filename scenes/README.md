# 场景配置

城市使用根目录的 `config.yaml`。选择[废墟](ruined.yaml)或[海岸](coast.yaml)时，程序重新读取基础配置并递归合并对应的 YAML，列表整体替换。

可在界面顶部切换，也可在启动时指定场景。

```powershell
$env:AIRCOMBAT_SCENE = "coast"
python main.py
Remove-Item Env:AIRCOMBAT_SCENE
```

Linux 可用 `AIRCOMBAT_SCENE=ruined python main.py`。

## 新增场景配置

- 文件名为 `scenes/<name>.yaml`，必须指定 `scene.name`、`visual.background_backend`、`visual.background_asset` 和 `visual.background_extent`。
- `scene.scale_auto: true` 根据地图范围安排基地和出生区域。关闭时还需指定 `base.position`、`simulation.spawn_band` 和 `simulation.spawn_altitude`。
- `scene.display_only: true` 标记展示场景，评估分数不与城市基线比较。
- 海岸使用 `scene.surface_placement` 按地表高度放置设施，`visual.water` 绘制水面，`visual.terrain_skirt` 仅补齐模型侧壁，不参与避障。

新增地图若要出现在顶部导航，还需更新 [Visual/tactical_ui.py](../Visual/tactical_ui.py) 中的 `MAPS` 和对应图标。
