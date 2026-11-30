# bbr

Task-flow / subsumption controller for the two T-maze configurations:

* **T-maze A** (no black mark) -> turn **left** at the T-junction.
* **T-maze B** (black mark in the first corridor) -> turn **right**.

The implementation is in [`bbr_controller.py`](bbr_controller.py); the Webots
entry point is `controllers/bbr/bbr.py`.

## zh_cn

### 实现方案

没有把所有东西塞进一个“状态机变量”，而是按 README 的任务流程拆成 5 个
subsumption 行为，每个行为只在被更高优先级行为压制时退出：

| 优先级 | 行为 | 触发 / 执行 |
| --- | --- | --- |
| 120 | `TURN_AT_JUNCTION` | 前方距离 < 0.065 m 且左右两侧都失去墙（T 字路口）。先直行到前方距离 ≤ 0.030 m（进入横臂中间），再原地转 90°。转向由**沿墙行为当前跟踪的那一侧**决定：沿左墙 -> 左转，沿右墙 -> 右转。 |
| 60 | `SEEK_RIGHT_WALL` | 任一地面传感器 < 600（黑色）。用 PD 把右侧距离调到 0.016 m，并且要等右侧距离明显小于左侧（`d2 + 0.004 < d5`）才退出。它只改变机器人在走廊里的横向位置，使右墙在物理上更近。 |
| 50 | `STOP` | 两个前向传感器都 < 0.040 m 且读数接近（正对一面平墙），同时左右两侧都 < 0.060 m。锁存并停车。 |
| 20 | `WALL_FOLLOW` | 默认行为。每帧比较 d5（左）和 d2（右），跟踪**距离更近的那面墙**；只有另一侧近出 0.006 m 以上才换边，避免抖动。两侧都失去读数（T 口）时保持上一次跟踪的墙并直行。用 PD 保持与墙的距离 0.021 m。 |
| -1 | `IDLE` | 兜底，输出 0。 |

`STOP` 的优先级故意低于 `SEEK_RIGHT_WALL` 和 `TURN_AT_JUNCTION`：机器人在
斜着靠近侧墙或原地转向时，前向传感器也可能短暂看到侧墙；如果停车优先级
最高就会误停。真正到达横臂末端时，转向/找右墙行为都不会激活，`STOP` 仍然
会接管。

### 黑色标记如何影响转向（不存 marker / turn / side flag）

黑色标记本身**不写入**任何变量。它只激活 `SEEK_RIGHT_WALL`，而这个行为
做的事情是改变机器人相对于墙的位置：一直往右靠，直到右侧距离明显小于
左侧。于是信息被“存”在了环境/机器人位姿里，而不是一个 `side=RIGHT` 之类
的标志位。

之后默认的 `WALL_FOLLOW` 每帧重新比较 d5/d2，发现右墙更近，就自然改为
沿右墙走。到 T 字路口时两侧都变成无读数（0.07 m 饱和），没有距离可比较，
沿墙行为保持上一次跟踪的一侧；`TURN_AT_JUNCTION` 就用这一侧决定左/右转。
没看到黑色标记时一直沿左墙，因此左转；看到黑色后右墙被弄得更近，因此
右转。也就是说，信息保存在**行为激活和机器人所处的墙边**，不是 marker
或方向变量。

### 关键参数（已在 Webots R2023b 中实测）

| 参数 | 值 | 说明 |
| --- | --- | --- |
| `FOLLOW_TARGET` | 0.021 m | 侧向传感器到墙的目标距离。走廊只有约 0.107 m 宽，所以原来 README 里 0.1 m 的偏置在这个世界不可行。 |
| `SEEK_TARGET` | 0.016 m | 看到黑色后向右墙靠的目标距离。 |
| `SIDE_OPEN` | 0.060 m | 大于此值认为该侧没有墙。 |
| `SIDE_HYSTERESIS` | 0.006 m | 换边所需的“另一侧更近”余量，防止沿墙摆动时左右乱切。 |
| `SEEK_HANDOFF_MARGIN` | 0.004 m | 黑色行为退出前，要求右侧比左侧至少近这么多。 |
| `FRONT_BLOCK` | 0.065 m | 前方小于此值认为前方有障碍。 |
| `ADVANCE_FRONT` | 0.030 m | 路口先直行，直到前方这么近再开始原地转。 |
| `STOP_FRONT` / `STOP_SIDE` | 0.040 / 0.060 m | 横臂末端停车条件。 |
| `BASE_SPEED` | `MAX_SPEED / 4.5` | 正常沿墙速度（rad/s）。 |
| `TURN_TIME` | 1.15 s | 在 `TURN_SPEED = MAX_SPEED/3` 下原地转约 90°（Webots 实测标定）。 |

PD 参数：沿墙 `KP=20, KD=50`，找右墙 `KP=10, KD=20`。距离传感器有量化
噪声，所以微分项做了低通滤波。

### 运行方法

1. 直接使用课程提供的 T-maze A / T-maze B world；**不要改 world 里的起点
   朝向、墙或黑色方块的位置**。黑色方块只在 T-maze B 模拟时出现。
2. 把 e-puck 的 controller 改成 `bbr`（即 `controllers/bbr/bbr.py`）。
   如果 world 里有 supervisor，就让它按原来的统一初始位姿复位；ER 的
   supervisor 里用的也是 `translation 0.007 0 0.35`、
   `rotation -0.5 0.5 0.5 2.09`。
3. 运行 `controllers/bbr/runtime.ini` 中配置的 Python（本机为
   `D:\env\py314\python.exe`），`PYTHONPATH` 指向
   `$(WEBOTS_HOME)/lib/controller/python`。

本地验证时我只在 `_tmp/` 下复制了 world 做测试，提交的 `worlds/` 文件没有
改动。

### 本地验证结果（Webots R2023b，`--batch --mode=fast`）

| 试验 | 结果 |
| --- | --- |
| T-maze A（无标记） | 沿左墙（d5 更近）→ 左转，停在左臂 `x ≈ -0.358 m`；~33 s 内完成。 |
| T-maze B（有标记） | 检测到黑色 → 右墙被移到更近（d2 更近）→ 右转，停在右臂 `x ≈ +0.363 m`。 |
| 起始朝向 ±10° 扰动 | 4/4 通过：A 两次都停左臂，B 两次都停右臂。 |

测试时机器人最终都停在横臂内、朝向沿臂方向；没有发生掉头。`STOP` 的
日志会打印停止时的前向和侧向距离，便于现场复核。判决性的日志是
`wall side -> left/right (d5=..., d2=...)`：它显示沿墙侧确实是由两个侧向
距离比较得到的。

### 调试

控制器在行为切换时向 stdout 打印行，例如：

```
[bbr] wall side -> left (d5=0.025, d2=0.032)
[bbr] action -> WALL_FOLLOW
[bbr] action -> SEEK_RIGHT_WALL
[bbr] seek complete -> right wall is nearer
[bbr] wall side -> right (d5=0.039, d2=0.020)
[bbr] turning right at junction
[bbr] stop: front=(0.039,0.039) sides=(0.034,0.022)
```

如果现场光照/地面材质变化导致地面传感器白/黑阈值漂移，只需改
`BLACK_THRESHOLD`（当前 600，白色约 850，黑色约 300）。

## en_us

Behaviour-based implementation of the task flow described above.  Five
actions are arbitrated by priority (turn 120 > seek-right-wall 60 > stop 50 >
wall-follow 20 > idle).  Wall following tracks whichever side sensor reports
the nearer wall.  The black marker never writes a turn-direction or side flag:
it activates the seek-right-wall behaviour, which physically moves the robot
until the right wall is clearly nearer; the ordinary wall follower then picks
the right side, and the junction turn uses the side currently being followed.
Tuned and validated in Webots R2023b on both maze configurations; the commit
does not modify the supplied world files.
