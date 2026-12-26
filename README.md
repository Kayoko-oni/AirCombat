# AirCombat

无人机集群攻防仿真。支持三维地形避障、局部 CBS 路径规划和实时态势显示。

## 启动

Windows 已安装依赖时可双击 `Start-AirCombat.cmd`。启动器优先使用项目的 `.venv`，否则使用系统 Python。首次安装请在项目根目录运行以下命令。

```bash
python -m pip install -r requirements.txt
python main.py
```

可用 `python main.py --scene coast --seed 17` 从海岸开始。`--scene` 也支持 `city` 和 `ruined`。启动器支持相同参数。

默认进入城市。顶部可切换城市、废墟、海岸或重开当前地图。换图会开始新一局，保留暂停状态和图层开关。

普通进攻机每队最多 5 架，以 V 形共同爬升，接近基地后散队。被近距离追上时可侧闪并留下 2 秒残影，冷却 5 秒，碰撞仍然生效。反辐射机独立行动。防守方分为环形哨位、近区支援和机动追逐三组。

## 操作

| 操作 | 方式 |
| --- | --- |
| 暂停或继续 | 空格或 `P` |
| 查看防守方参考航线 | `T`，金色实线。局部 CBS 会按需修正实际速度 |
| 查看轨迹和目标 | 打开「目标连线」可见编队细线，青色虚线指向目标，琥珀色虚线指向残影 |
| 调整视角 | 拖动旋转，滚轮缩放，右键或 `R` 复位，底部可切换俯视 |
| 单机跟拍 | 点击飞机或雷达图标记，或按 `F`。拖动旋转，滚轮调整距离，侧栏切换飞机、查看近 5 秒高度和速度，`Esc` 退出跟拍 |
| 查看态势 | 双箭头为编队，三角为单机，侧闪时变为琥珀色。蓝点为防守机，蓝环刻度为守位，白菱形为基地，青框为在线雷达 |
| 调试 | 打开控制台输入 `help` 或 `stats`，回车执行，`Esc` 收起 |
| 飞行回放 | 底部「飞行回放」或 `B`。拖动时间轴，`←` `→` 逐帧，空格播放或暂停，点击倍速切换 0.5×、1× 和 2× |
| 返回现场 | `Esc` 或 `B` 返回并保持暂停，顶部「继续」恢复仿真 |

回放默认保留本局最近 10 秒，记录机群、航线、雷达、爆炸和基地血量。时间轴蓝色表示减员，橙色表示雷达离线，红色表示基地受损。回放和暂停时都能切换图层。

## 配置与测试

在 [config.yaml](config.yaml) 中调整仿真和 `path_planning` 参数。`assignment.solver` 默认使用 `exact` 精确匹配，设为 `auction` 使用原拍卖算法。另见[场景配置](scenes/README.md)和[环境、评估与资产许可](SETUP.md)。

三维导航下可调整 `formations`。默认留守比例 `reserve_fraction` 为 65%，其中固定哨位 `fixed_fraction` 占防守总数的 50%。设 `squad_size: 1` 关闭编队，`barrier: false` 恢复巡逻，`dodge: false` 关闭侧闪。压测加 `--formations` 可启用编队与布防。

无窗口运行会完整模拟出生、碰撞与基地受损。报告包含存活峰值、导航统计和每帧计算耗时，不含地图加载和渲染。固定种子仅控制随机数，限时规划仍可能因机器负载产生差异。

```bash
python main.py --headless --seconds 45 --seed 17 --report tests/reports/round.json
python -m unittest discover -s tests/unit -q
python tools/bench_navigation.py --scene city --count 100 --frames 300 --mesh-check
```
