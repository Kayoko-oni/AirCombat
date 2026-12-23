# AirCombat

无人机集群攻防仿真。支持三维地形避障、局部 CBS 路径规划和实时态势显示。

## 启动

在项目根目录运行以下命令。

```bash
python -m pip install -r requirements.txt
python main.py
```

默认进入城市。顶部可切换城市、废墟、海岸或重开当前地图。换图会开始新一局，保留暂停状态和图层开关。

## 操作

| 操作 | 方式 |
| --- | --- |
| 暂停或继续 | 空格或 `P` |
| 查看防守方参考航线 | `T`，金色实线。局部 CBS 会按需修正实际速度 |
| 查看轨迹和目标 | 底部工具栏，轨迹按机型着色，目标连线为青色虚线 |
| 调整视角 | 拖动旋转，滚轮缩放，右键或 `R` 复位，底部可切换俯视 |
| 查看态势 | 右侧小地图中红三角为进攻方，蓝点为防守方，白菱形为基地，青框为在线雷达 |
| 调试 | 打开控制台输入 `help` 或 `stats`，回车执行，`Esc` 收起 |
| 飞行回放 | 控制台输入 `replay 5` 回放最近 5 秒，`seek 2` 查看 2 秒前，`live` 回到当前帧，`resume` 继续仿真 |

暂停时仍可切换图层。飞行回放仅保留本局最近 10 秒的机群、航线、目标和基地血量。

## 配置与测试

在 [config.yaml](config.yaml) 中调整仿真和 `path_planning` 参数。另见[场景配置](scenes/README.md)和[环境、评估与资产许可](SETUP.md)。

```bash
python -m unittest discover -s tests/unit -q
python tools/bench_navigation.py --scene city --count 100 --frames 300 --mesh-check
```
