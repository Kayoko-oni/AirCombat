# 环境、依赖与用法

## 1. 运行环境（已验证）

- 系统：Ubuntu 24.04（Wayland + XWayland）
- Python：3.10（conda 环境 `torch_clean`）
- Open3D：**0.19.0**
- GPU：Intel UHD（核显）+ NVIDIA RTX 4060 Laptop（prime on-demand）

## 2. 安装

```bash
conda create -n torch_clean python=3.10 -y
conda activate torch_clean
pip install -r requirements.txt
# requirements.txt 已含 open3d / numpy / pyyaml / matplotlib
```

若使用其他环境，请确认 Open3D 版本为 0.19.x（部分 API 在 0.17 以下不兼容）。

## 3. 启动

```bash
cd AirCombat
./run_gui.sh                         # 训练场景 city（自动走 NVIDIA 独显）
AIRCOMBAT_SCENE=ruined ./run_gui.sh  # 废墟展示
AIRCOMBAT_SCENE=coast  ./run_gui.sh  # 海岸展示
```

- `run_gui.sh` 通过 `__NV_PRIME_RENDER_OFFLOAD=1` 强制独显；没有 NVIDIA 时直接
  `python main.py` 即可（会用核显）。
- 场景由 `scenes/<name>.yaml` 覆盖 `config.yaml`；不设 `AIRCOMBAT_SCENE` 时就是 city 训练场景。

## 4. 场景资产

`Data/maps/` 下三个 glb（约 222 MB）已随仓库提交：

| 文件 | 场景 | 许可 |
|---|---|---|
| `city.glb` | 训练 | CC BY, SpatialNeglect |
| `city_ruined.glb` | 废墟展示 | Free Standard, dasy444 |
| `coast.glb` | 海岸展示 | CC BY, Metazeon |

原始旧模型 `3d66.com_JJI54558918189.obj` 保留在 `Data/maps/`（legacy 后端兼容）。

## 5. 交互

- 底部命令栏：`help / paths / trails / dashed / pause / resume / reset / stats / quit`
- 键盘：`R` 重置视角、`P` 暂停、`T` 路径
- 鼠标：左键球面环绕（不滚转）、滚轮缩放

## 6. 评估

```bash
PY=/home/wsy/anaconda3/envs/torch_clean/bin/python

# 主基线（20 seeds × 3 reps × 40 s）
$PY tools/eval_baseline.py --seeds 1000-1019 --repeats 3 --seconds 40 \
    --out ../aircombat_notes/guide/baseline_v6.json

# 同 seed 噪声
$PY tools/eval_baseline.py --seeds 1000 --repeats 5 --seconds 40 \
    --out ../aircombat_notes/guide/baseline_v6_std_seed1000.json

# headless 诊断（四门：cbs/agents/peak/exceptions）
$PY tools/diag_viz.py sim --seconds 30 --seed 7

# 单元测试
$PY -m unittest discover -s tests -p "test_*.py" -q
```

- 当前基线：**v6 = 651.10 ± 40.04**（n=60），见 `aircombat_notes/guide/baseline_v6.json`；
- A/B 请用同一组 seed 做配对比较；单次运行只作冒烟。

## 7. 目录

```
AirCombat/
  main.py                 # 仿真主循环
  config.yaml             # 默认（city 训练场景）
  scenes/                 # 场景覆盖（ruined/coast）
  Data/maps/              # 资产（三个 glb + 旧 obj）
  utils/background_loader.py  # legacy/model 双后端 + 地形表面
  base/radar_facility.py  # 雷达
  tools/                  # eval / diag
  tests/                  # 71 个测试
  run_gui.sh              # 独显启动
```

## 8. 已知问题

- 崎岖地形（海岸）的 2D A* 性能差，surface 场景暂不启用路径规划；
  详见 `aircombat_notes/guide/S9c_path_planning_notes.md`。
- 绕行使常规进攻方变慢，v6 的 base_hits 偏低（1.7）。
- 雷达受威胁时的防守优先级未实现。
