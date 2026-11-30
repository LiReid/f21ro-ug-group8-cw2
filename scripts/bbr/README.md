# bbr

Behaviour-based (subsumption) controller for the two T-maze configurations:

* **T-maze A** (no black mark) -> turn **left** at the T-junction.
* **T-maze B** (black mark in the first corridor) -> turn **right**.

The implementation is in [`bbr_controller.py`](bbr_controller.py); the Webots
entry point is `controllers/bbr/bbr.py`.

## zh_cn

### 总体结构

控制器由 `ActionManager` 按优先级仲裁。`ActionManager` 每一步先对所有
action 调用 `update(data)`（包括当前被压制的 action），再按优先级选第一个
`activation(data) > 0.5` 的执行。这样左右两个沿墙行为即使在被压制时也能
持续根据传感器更新自己的激活状态。

当前共有 8 个 action 实例 / 6 类行为：

| 优先级 | action | 作用 |
| --- | --- | --- |
| 200 | `START` | 起步对准。原始 world 的机器人保存姿态是朝右的，这里先原地左转，直到面向走廊且左右侧墙都可见，再向左靠，直到左墙明显更近。完成后永久退出。 |
| 121 | `TURN_RIGHT` | 右转。只有 `FOLLOW_RIGHT` 激活且到达 T 口时才能启动。 |
| 120 | `TURN_LEFT` | 左转。只有 `FOLLOW_LEFT` 激活且到达 T 口时才能启动。两个 turn 互相抑制，正常不会同时运行。 |
| 60 | `SEEK_RIGHT_WALL` | 看到黑色标记后，用 PD 把机器人往右墙靠，直到右墙明显比左墙近；黑线消失后仍保持，直到条件满足。 |
| 50 | `STOP` | 到达横臂末端：两个前向读数都小且接近，同时左右两侧都近。锁存停车。 |
| 20 | `FOLLOW_LEFT` / `FOLLOW_RIGHT` | 两个独立的 PD 沿墙行为。每一步由 `near_side()` 比较 d5（左）和 d2（右），哪边近哪个的 `active=True`；两侧都没有读数（T 口开口）时保持原来的激活状态并直行。 |
| -1 | `IDLE` | 兜底，输出 0。 |

`STOP` 的优先级低于 `START`、`TURN_*` 和 `SEEK_RIGHT_WALL`：起步旋转、靠右墙
或原地转向时，前向传感器可能短暂看到侧墙；如果停车优先级最高会误停。真正
到横臂末端时，上述行为都已经完成/不激活，`STOP` 仍然会接管。

### 黑色标记如何影响转向

黑色标记本身**不写入** `saw_mark`、`turn_right` 或 `side` 这类变量。它只
激活 `SEEK_RIGHT_WALL`：

1. `SEEK_RIGHT_WALL` 先往右靠到 `d2 < SEEK_TARGET + 0.004`（记录已到达），
   然后等黑线消失且当前 `d2 + 0.004 < d5`，即右墙在物理上明显更近，才退出。
2. 它退出后，`FOLLOW_RIGHT.update()` 在下一次比较中发现右墙更近，自然把
   `FOLLOW_RIGHT` 激活；`FOLLOW_LEFT` 同时失活。
3. 到 T 口时左右两侧都饱和（约 0.07 m），`near_side()` 返回 `None`，两个
   follower 都保持原来的激活状态；`FOLLOW_RIGHT` 继续激活。
4. `TURN_RIGHT` 的启动条件就是 `FOLLOW_RIGHT.active` 且到达 T 口，所以右转。

没有黑色标记时，全程 `FOLLOW_LEFT` 更近并保持激活，T 口时 `TURN_LEFT` 启动，
于是左转。信息保存在**机器人相对墙的横向位置**和**持续激活的 follower**
里；后者属于 coursework 允许的“behaviour activation may persist”，而不是
marker 或转向标志。

`START` 的 `phase` 只记录起步对准进度，不携带 marker/转向信息。

### 起步对准（不改 world）

原始 `worlds/e-puck_Robotics_TMaze_Webots2023.wbt` 里 e-puck 保存的
`rotation` 是 `-0.954898 -0.209392 -0.210533 1.616671`，即朝右、略朝上。
提交的 world 不能改，所以控制器里用 `START` 处理：

- `ROTATE`：原地左转，直到 `front_distance > 0.066`、`d2` 和 `d5` 都
  `< 0.060`，并用 `d6 <= d1` 区分“真正面向走廊”和“只是前方暂时开阔”。
- `LEAN`：`left=1.1, right=1.4` rad/s，向左靠，直到 `d5 + 0.006 < d2`。
- `DONE`：交给 `FOLLOW_LEFT`，之后按正常流程走。

原始姿态下起步旋转约 2.5 s；如果使用 supervisor 把机器人复位成面向走廊的
姿态，`START` 会很快完成，不会额外旋转。

### 关键参数（Webots R2023b，原始 world 姿态实测）

| 参数 | 值 | 说明 |
| --- | --- | --- |
| `STARTUP_TIME` | 0.2 s | 等 Webots 初始化传感器，期间输出 0。 |
| `START_SPIN_SPEED` | 1.2 rad/s | 起步原地左转的轮速。 |
| `START_LEAN_LEFT` / `START_LEAN_RIGHT` | 1.1 / 1.4 rad/s | 起步向左靠时的左右轮速。 |
| `START_FRONT_CLEAR` | 0.066 m | 两个前向传感器都大于此值才算前方开阔。 |
| `START_MARGIN` | 0.006 m | 左墙要比右墙近这么多，起步左靠才结束。 |
| `FOLLOW_TARGET` | 0.021 m | 沿墙时侧向传感器到墙的目标距离。走廊只有约 0.107 m 宽，原来 0.1 m 的偏置在这个 world 不可行。 |
| `SEEK_TARGET` | 0.016 m | 看到黑色后向右墙靠的目标距离。 |
| `SEEK_HANDOFF_MARGIN` | 0.004 m | 退出找右墙前，右墙必须比左墙近这么多。 |
| `SIDE_OPEN` | 0.060 m | 大于此值认为该侧没有墙；`near_side()` 返回 `None`，沿墙行为直行。 |
| `FRONT_BLOCK` | 0.065 m | 前方小于此值认为到达 T 口。 |
| `ADVANCE_FRONT` | 0.030 m | T 口先直行到前方这么近，再开始原地转。 |
| `STOP_FRONT` / `STOP_HARD_FRONT` | 0.040 / 0.020 m | 横臂末端的正常/紧急停车前向阈值。 |
| `STOP_FRONT_BALANCE` | 0.012 m | 两个前向读数之差小于此值才算正对平墙。 |
| `STOP_SIDE` | 0.060 m | 停车时要求左右两侧都小于此值。 |
| `BASE_SPEED` | `MAX_SPEED / 4.5` | 正常沿墙速度（rad/s）。 |
| `SEEK_SPEED` | `MAX_SPEED / 5.0` | 找右墙时的低速。 |
| `TURN_SPEED` | `MAX_SPEED / 3.0` | 原地转向轮速。 |
| `TURN_TIME` | 1.15 s | 在上述轮速下原地约 90°（Webots 实测标定）。 |

PD：沿墙 `KP=20, KD=50`；找右墙 `KP=10, KD=20`。距离传感器有量化噪声，
微分项做了低通滤波。

### 运行方法

1. 直接使用课程提供的 T-maze A / T-maze B world。**不要修改 world 里的
   机器人起点/朝向、墙或黑色方块位置**；原始保存姿态就是朝右的，`START`
   会处理。黑色方块只在 T-maze B 模拟时出现。
2. 把 e-puck 的 controller 改成 `bbr`（即 `controllers/bbr/bbr.py`）。
3. `controllers/bbr/runtime.ini` 是每台机器自己的配置（已被 `.gitignore`），
   设置 `PYTHONPATH` 指向 `$(WEBOTS_HOME)/lib/controller/python`，并把
   `[python] COMMAND` 指向本机 Webots 可用的 Python 解释器。

当前代码只使用 e-puck 的 8 个 proximity 传感器（ps0–ps7）和 3 个地面传感器
（gs0–gs2），不使用 GPS、camera 或 tof。

### 本地验证结果

用**原始 world 保存姿态**（未修改 translation/rotation）在 Webots R2023b
`--batch --mode=fast --no-rendering` 下测试：

| 试验 | 结果 |
| --- | --- |
| T-maze A（无标记） | `START` → `FOLLOW_LEFT` → `TURN_LEFT` → 左臂，停在 `x ≈ -0.357 m`，`z ≈ -0.155 m`；约 35 s（含起步旋转约 2.5 s）。 |
| T-maze B（有标记） | `START` → `FOLLOW_LEFT` → `SEEK_RIGHT_WALL` → `FOLLOW_RIGHT` → `TURN_RIGHT` → 右臂，停在 `x ≈ +0.362 m`，`z ≈ -0.155 m`；约 35 s。 |

两次最终朝向都沿横臂，没有掉头。测试只在 `_tmp/` 下临时副本中进行（临时
切换 controller、按 T-maze B 的状态放置黑块），提交的 `worlds/` 文件没有
改动。

### 调试日志

控制器在 action 切换、找右墙完成、停车时打印：

```
[bbr] action -> START
[bbr] action -> FOLLOW_LEFT
[bbr] action -> SEEK_RIGHT_WALL
[bbr] seek complete -> right wall is nearer
[bbr] action -> FOLLOW_RIGHT
[bbr] action -> TURN_RIGHT
[bbr] stop: front=(0.039,0.038) sides=(0.034,0.021)
```

A（无标记）大致是：

```
START -> FOLLOW_LEFT -> TURN_LEFT -> FOLLOW_RIGHT -> FOLLOW_LEFT -> STOP
```

转向后 `FOLLOW_*` 的两次切换只是 `near_side()` 在横臂里重新比较左右墙的
结果，不影响已经完成的转向。

地面传感器白色约 850、黑色约 300；如果现场材质/光照导致阈值漂移，改
`BLACK_THRESHOLD`（当前 600）。`BLACK_MIN_SUM` 用于排除启动阶段三个
ground sensor 全 0 的读数。

## en_us

Behaviour-based controller for the T-maze.  Eight actions are arbitrated by
priority: START (200), TURN_RIGHT (121), TURN_LEFT (120), SEEK_RIGHT_WALL
(60), STOP (50), FOLLOW_LEFT/FOLLOW_RIGHT (20), IDLE (-1).  The two followers
are separate behaviours; `update()` recomputes which one is active from
`d5`/`d2` every step, so the black mark never writes a side or turn flag.  The
mark only activates SEEK_RIGHT_WALL, which physically moves the robot until
the right wall is clearly nearer; the right follower then becomes active and
enables TURN_RIGHT at the junction.  START removes the dependence on the
saved initial pose: the supplied world starts the e-puck facing right, so the
controller rotates in place and leans left before normal wall following.  The
supplied world files are not modified.

Validated in Webots R2023b with the original saved pose: T-maze A reaches the
left arm (`x ≈ -0.357 m`), T-maze B reaches the right arm (`x ≈ +0.362 m`).
