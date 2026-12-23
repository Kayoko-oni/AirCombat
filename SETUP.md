# 环境与评估

## 运行环境

安装和启动命令见 [README](README.md)。已验证的环境包括 Windows 上的 Python 3.13 与 Open3D 0.20.0，以及原项目记录的 Ubuntu 24.04、Python 3.10 与 Open3D 0.19.0。

- 界面使用 Pillow 绘制。找不到支持的中文字体时显示英文。
- Linux 双显卡机器可用 `run_gui.sh` 启动 NVIDIA 独显。使用前检查脚本里的 `PY` 是否指向本机解释器。

## 无窗口评估

```bash
python tools/eval_baseline.py --seeds 1000-1019 --repeats 3 --seconds 40 --out tests/reports/eval_report_city.json
```

比较算法时使用相同的城市配置、种子和时长。废墟与海岸属于展示场景。导航压测不计入模型加载与渲染时间。

## 场景资产

地图文件位于 `Data/maps/`，旧版 OBJ 模型保留用于兼容。

| 文件 | 作者 | 许可 |
| --- | --- | --- |
| `city.glb` | SpatialNeglect | CC BY |
| `city_ruined.glb` | dasy444 | Free Standard |
| `coast.glb` | Metazeon | CC BY |

其他模型的来源和许可见 [无人机](Data/models/drones/CREDITS.md)、[基地](Data/models/base/CREDITS.md)、[雷达](Data/models/radar/CREDITS.md)和[特效](Data/models/effects/CREDITS.md)。
