# BBR 复跑与唯一失败 trial 的诊断（2026-12-06）

本目录是对 `results/bbr/eval_*` 的独立复跑和失败日志补齐，用于回答
`docs/Task4_report.md` 中原来“BBR 失败日志为空、原因只能推断”的缺口。

## 1. 复跑结果：102/102 逐字段一致

环境：Webots R2023b（`D:/IDE/Webots`），与归档评估相同的 world、supervisor、
随机种子和 60 s 上限；使用 `scripts/bbr/evaluate.py`，未修改控制器逻辑。

| 条件 | trial 数 | 与 `results/bbr/eval_*` 的字段差异 |
| --- | ---: | ---: |
| `eval_standard` | 20 | 0 |
| `eval_robust` | 60 | 0 |
| `eval_noise05` | 10 | 0 |
| `eval_yaw15` | 12 | 0 |
| **合计** | **102** | **0** |

比较字段：`success, success_time, wrong_turn, timed_out, steps, path_length,
final_x, final_z, touch_steps, close_steps`。复跑的 CSV/summary 在
`results/bbr/rerun_20261206/`；机器可读的核对结果在
`reproduction_check.json`。

## 2. 失败 trial 的复现与 action 日志

失败 trial：T 迷宫 A，yaw −5°，noise 0.02，seed 1001（trial 1）。

复跑结果与归档完全一致：

- `success = false`，`wrong_turn = true`，`timed_out = true`
- `steps = 1875`（60 s），`path_length = 0.86166 m`
- 终点 `(+0.36342, −0.15471)`，`touch_steps = 0`，`close_steps = 0`

带日志的复跑（`rerun_logged.py`）逐控制步记录 action、d2/d5、follower 激活状态。
完整日志在 `failure_A_y-5_n0.02_t1/actions.csv`，轨迹在
`failure_A_y-5_n0.02_t1/run/trace.csv`。

### 实际发生的事

1. `START → FOLLOW_LEFT`（t = 0.288 s），与成功 trial 相同。
2. 在 **0.416 s 到 1.984 s** 之间，`near_side()` 在左右之间反复翻转
   **23 次**；`FOLLOW_LEFT` 和 `FOLLOW_RIGHT` 交替激活。
   - 这些切换时 `abs(d2 − d5)` 的中位数只有 **0.63 mm**，最小 **0.027 mm**；
     25 次切换（23 次在 T 口前、2 次在转向后）中有 **14 次** 小于 `noise 0.02` 的距离噪声标准差 **1.4 mm**。
   - 这不是黑线造成的：整个 trial `SEEK_RIGHT_WALL` **从未激活**
     （`seek_seeking = 0` 全程），A 图的黑标本来也在地面以下。
3. **1.984 s** 的最后一次翻转停在 `FOLLOW_RIGHT`；之后 `near_side()` 一直返回
   `right`（例如 t = 16.64 s 时 d2 = 0.0203 m，d5 = 0.0330 m），PD 沿墙把机器人
   稳定地带在右墙一侧。
4. 到 T 口时两侧都打开：t = 17.536 s 时 d2 = d5 = 0.0700 m，
   `near_side()` 返回 `None`；两个 follower 保持原激活，`FOLLOW_RIGHT` 仍为 active。
5. 因此 `TURN_RIGHT` 在 **t = 17.568 s** 满足启动条件（FR active + 到 T 口），
   机器人右转进入错误臂，跑满 60 s。

**确认的因果链：** yaw −5° 与 noise 0.02 的组合在起步阶段把 d2/d5 的比较推得足够近，
一次噪声样本使 `near_side()` 翻到右侧；随后沿墙 PD 把“右侧”变成稳定的物理状态，
T 口再靠 follower 的持续激活把这个错误带过去。**不是** T 口当场判错，也**不是**
误检黑线。

### 对照 trial（同一日志格式）

| trial | 结果 | 用时 / 路径 | T 口前 follower 切换 |
| --- | --- | --- | ---: |
| A, yaw −5, noise 0, seed 1001 | 成功，左转 | 30.656 s / 0.81611 m | 0 |
| A, yaw 0, noise 0.02, seed 1001 | 成功，左转 | 30.560 s / 0.81516 m | 0 |
| A, yaw 0, noise 0, seed 1000 | 成功，左转 | 30.592 s / 0.81588 m | 0 |
| A, yaw −5, noise 0.02, seed 1000 | 成功，左转 | 30.656 s / 0.81609 m | 2（最终 FL） |
| A, yaw −5, noise 0.02, seed 1002 | 成功，左转 | 30.592 s / 0.81432 m | 0 |
| **A, yaw −5, noise 0.02, seed 1001** | **失败，右转** | **60 s / 0.86166 m** | **23（最终 FR）** |

同一格的其他种子（1000、1002）都成功，说明这是**特定噪声样本 + 起始偏差**触发的
边界事件，不是 yaw −5° 单独造成的确定性错误。

## 3. 文件

| 文件 | 内容 |
| --- | --- |
| `reproduction_check.json` | 102 次复跑与归档的逐字段核对；失败日志统计 |
| `rerun_logged.py` | 单 trial 带日志复跑脚本（复用 `scripts/bbr/evaluate.prepare_world`） |
| `plot_bbr_failure.py` | 生成 `docs/figures/bbr_failure_diagnosis.png` |
| `failure_A_y-5_n0.02_t1/actions.csv` | 失败 trial 的逐控制步 action/d2/d5/follower 日志 |
| `failure_A_y-5_n0.02_t1/run/trace.csv` | 失败 trial 的 x/z 轨迹 |
| `success_A_y0_n0_t0/` | 成功 A trial 的日志与轨迹（对照） |
| `control_A_y-5_n0_t1/` | 只加 yaw、不加噪声的对照 |
| `control_A_y0_n0.02_t1/` | 只加噪声、不加 yaw 的对照 |
| `cell_A_y-5_n0.02_t0/` | 同一格 seed 1000（成功；2 次早期切换后回到 FL） |
| `cell_A_y-5_n0.02_t2/` | 同一格 seed 1002（成功；0 次切换） |
| `results/bbr/rerun_20261206/` | 四组复跑 CSV 与 summary |

## 4. 复跑命令

```sh
# 全量复跑（约 6 分钟）
python scripts/bbr/evaluate.py --mazes A,B --trials 10 --yaw-list=0 --noise-list=0 \
    --out results/bbr/rerun_20261206/eval_standard
python scripts/bbr/evaluate.py --mazes A,B --trials 3 \
    --yaw-list=-10,-5,0,5,10 --noise-list=0,0.02 \
    --out results/bbr/rerun_20261206/eval_robust
python scripts/bbr/evaluate.py --mazes A,B --trials 5 --yaw-list=0 --noise-list=0.05 \
    --out results/bbr/rerun_20261206/eval_noise05
python scripts/bbr/evaluate.py --mazes A,B --trials 3 --yaw-list=-15,15 --noise-list=0 \
    --out results/bbr/rerun_20261206/eval_yaw15

# 失败 trial 带 action 日志
python results/bbr/diagnosis/rerun_logged.py --maze A --yaw -5 --noise 0.02 \
    --seed 1001 --trial 1 --out /tmp/bbr_failure_logged
```

`rerun_logged.py` 只替换生成的机器人 shim：它继承 `WebotRobot` 以保持传感器、
噪声和步长不变，并包装 `ActionManager.tick` 写 CSV；`bbr_controller.py` 的控制逻辑
没有被修改。
