# Stream 生成器生成轨迹详解：以转动门把手（`get_turn_knob_handle_motion_gen`）为例

> 对应源码：`pybullet_planning/pybullet_tools/pr2_streams.py` 第 1069 行

---

## 一、前提：Stream 在整个系统中的位置

在 PDDLStream 框架中，**Stream 生成器**是连接"符号规划"和"连续值运动规划"的桥梁。

符号规划器只知道 `pull_handle` 这个动作存在，但它不知道：
- 手臂该摆什么姿势（`aq1` → `aq2`）
- 中间要插值多少步
- 每一步手臂关节角度具体是多少

Stream 生成器就是来回答这些问题的。它被注册在 `pr2_agent.py` 的 `get_stream_map()` 中：

```python
'plan-arm-turn-knob-handle': from_fn(get_turn_knob_handle_motion_gen(p, collisions=c, **tc))
```

当 PDDLStream 规划器需要一个 `KinTurnKnob` 或类似的连续约束时，就会调用这个 Stream。

---

## 二、转动门把手的物理直觉

转动门把手和拉门不同：

| | 拉门 | 转旋钮 |
|--|------|--------|
| 基座 | **移动**（机器人要跟着门走） | **固定**（站在原地） |
| 手臂 | 基本固定 | **旋转**（腕部跟着旋钮转） |
| 运动轴 | 门的铰链轴 | 旋钮的自转轴 |

**核心思路**：旋钮在旋转时，把手上的某一点绕旋钮轴做圆弧运动。因为 PR2 已经抓住了把手，所以机器人只需要用**手臂的最后一个关节（腕部旋转，`wrist_roll`）**来补偿这个旋转，就能保持夹爪与把手的相对位姿不变。

---

## 三、Stream 生成器的完整执行流程

### 3.1 函数签名与输入

```python
def get_turn_knob_handle_motion_gen(problem, collisions=True, teleport=False,
                                    num_intervals=15, visualize=False, verbose=False):
    def fn(a, o, pst1, pst2, g, bq1, aq1, fluents=[]):
        ...
    return fn
```

**输入参数说明**：

| 参数 | 类型 | 含义 |
|------|------|------|
| `a` | str | 手臂名，如 `'left'` |
| `o` | tuple | 物体元组 `(body_id, joint_id)`，即旋钮 |
| `pst1` | `Position` | 旋钮起始关节位置 |
| `pst2` | `Position` | 旋钮目标关节位置 |
| `g` | `HandleGrasp` | 抓取姿态（夹爪相对于把手的位姿） |
| `bq1` | `Conf` | 起始基座构型（x, y, theta） |
| `aq1` | `Conf` | 起始手臂构型（7 个关节角度） |
| `fluents` | list | 运动过程中的流事实（如已被抓取的物体） |

### 3.2 执行步骤

#### 步骤 1：恢复初始状态

```
saver.restore()       # 恢复机器人到调用前的状态（防止多次调用互相污染）
pst1.assign()         # 在 PyBullet 中将旋钮设到起始角度
bq1.assign()          # 将基座设到起始位姿
aq1.assign()          # 将手臂设到起始构型
```

这一步确保每次调用 Stream 时，仿真世界都处于一个确定的可复现状态。

#### 步骤 2：获取相关对象信息

```
arm_joints = get_arm_joints(robot, a)        # 查询左臂的 7 个关节索引
joint_object = BODY_TO_OBJECT[o]             # 获取旋钮对象本体
old_pose = get_link_pose(body, handle_link)  # 获取把手链接的当前位姿
```

#### 步骤 3：逐帧插值生成轨迹

将旋钮从 `pst1` 到 `pst2` 的旋转拆成 `num_intervals` 步（默认 15 步）：

```
apath = []         # 存放手臂构型序列

for i in range(num_intervals):
    # 3.1 计算这一步的旋钮关节角度
    change = (i + 1) / num_intervals * (pst2.value - pst1.value)
    value  = change + pst1.value

    # 3.2 在 PyBullet 中将旋钮设到这个角度
    set_joint_position(body, joint, value)

    # 3.3 获取旋钮转动后的新把手位姿
    new_pose = get_link_pose(body, handle_link)

    # 3.4 计算手臂应该如何补偿这个旋转
    # 核心：只改变最后一个关节（wrist_roll）
    aconf_after = list(aq1.values)      # 复制起始构型
    aconf_after[-1] -= change            # 腕部旋转关节减去旋钮转角

    aq_after = Conf(robot, arm_joints, aconf_after)

    # 3.5 在 PyBullet 中试探性地设为这个手臂构型
    set_joint_positions(robot, arm_joints, aconf_after)

    # 3.6 碰撞检测：检查机器人是否与任何障碍物碰撞
    if 机器人与障碍物发生碰撞:
        回退到上一步的构型
        终止插值，跳出循环

    # 3.7 无碰撞，保存这一步的手臂构型
    apath.append(aq_after)
```

**关键理解**：为什么 `aconf_after[-1] -= change`？

因为 PR2 手臂的最后一个关节是 `l_wrist_roll_joint`，它是一个绕手臂纵轴的旋转关节。当旋钮绕自己的轴旋转了 `change` 弧度时，如果手腕也反向旋转同样的角度，夹爪相对于旋钮的朝向就保持不变，从而维持稳定抓取。

#### 步骤 4：轨迹质量检验

```
if len(apath) < num_intervals * 0.25:
    return None     # 有效步数太少（不到 25%），认为轨迹不可行
```

#### 步骤 5：构建返回对象

```
# 将手臂构型序列包装为 Trajectory 对象
at = Trajectory(apath)

# 包装为 Commands 对象（带状态保存器，用于执行时回滚）
arm_cmd = Commands(State(), savers=[BodySaver(robot)], commands=[at])

# 最终构型
aq2 = apath[-1]     # 如果和 aq1 相同，则直接用 aq1（节省对象）

# 返回给 PDDLStream
return (aq2, arm_cmd)
```

### 3.3 返回值说明

Stream 返回一个元组 `(aq2, arm_cmd)`：

| 返回值 | 类型 | 作用 |
|--------|------|------|
| `aq2` | `Conf` | 转动完成后的手臂构型，用于 PDDL 的 `AtAConf` 效果 |
| `arm_cmd` | `Commands` | 包含 `Trajectory` 的可执行命令对象，后续被 `post_process()` 取出并转成 `MoveArmAction` 序列 |

---

## 四、与 PDDL 符号层的衔接

PDDL 中对应的动作大概是：

```lisp
(:action turn_knob
  :parameters (?a ?o ?p1 ?p2 ?g ?q ?aq1 ?aq2 ?at)
  :precondition (and (Joint ?o) (not (= ?p1 ?p2))
                     (AtPosition ?o ?p1) (AtHandleGrasp ?a ?o ?g)
                     (KinTurnKnob ?a ?o ?p1 ?p2 ?g ?q ?aq1 ?aq2 ?at)
                     (AtBConf ?q) (AtAConf ?a ?aq1))
  :effect (and (AtPosition ?o ?p2) (not (AtPosition ?o ?p1))
               (AtAConf ?a ?aq2) (not (AtAConf ?a ?aq1))
               ...))
```

其中 `KinTurnKnob` 就是 Stream 输出的**流事实**。PDDLStream 在求解时调用 `get_turn_knob_handle_motion_gen` 来实例化 `?aq2` 和 `?at`。

---

## 五、伪代码（完整版）

```python
def get_turn_knob_handle_motion_gen(problem, collisions=True, teleport=False,
                                    num_intervals=15):
    """
    返回一个闭包函数 fn，用于为"转动旋钮"动作生成手臂轨迹。
    
    调用时机：PDDLStream 在规划过程中需要实例化 KinTurnKnob 约束时。
    """
    robot = problem.robot
    world = problem.world
    saver = BodySaver(robot)          # 保存调用前的机器人状态，用于隔离
    obstacles = problem.fixed if collisions else []

    def fn(arm, obj, pst1, pst2, grasp, bq1, aq1, fluents=[]):
        # ========== 前提检查 ==========
        if pst1.value == pst2.value:   # 起始和目标相同，无需运动
            return None

        # ========== 恢复初始状态 ==========
        saver.restore()                # 回滚到干净的初始状态
        pst1.assign()                  # 旋钮设到起始角度
        bq1.assign()                   # 基座设到起始位姿
        aq1.assign()                   # 手臂设到起始构型

        arm_joints = get_arm_joints(robot, arm)

        # 获取旋钮对象和它的把手链接
        joint_obj = world.BODY_TO_OBJECT[obj]
        handle_link = joint_obj.handle_link

        # ========== 逐帧插值 ==========
        apath = []                     # 手臂构型路径点列表

        for i in range(num_intervals):
            # 1. 计算这一步旋钮应该转到的角度
            ratio = (i + 1) / num_intervals
            change = ratio * (pst2.value - pst1.value)
            knob_angle = pst1.value + change

            # 2. 在 PyBullet 中将旋钮设到这个角度
            set_joint_position(obj_body, obj_joint, knob_angle)

            # 3. 读取旋钮转动后的把手位姿
            new_handle_pose = get_link_pose(obj_body, handle_link)

            # 4. 计算补偿旋转后的手臂构型
            #    核心：只有最后一个关节（wrist_roll）跟着转
            new_arm_values = list(aq1.values)
            new_arm_values[-1] -= change       # 腕部反向补偿旋钮转角
            aq_after = Conf(robot.body, arm_joints, new_arm_values)

            # 5. 在 PyBullet 中试探应用这个手臂构型
            set_joint_positions(robot.body, arm_joints, new_arm_values)

            # 6. 碰撞检测
            has_collision = False
            for obst in obstacles:
                if check_collision(robot.body, obst):
                    has_collision = True
                    break

            if has_collision:
                # 发生碰撞：回退到上一步，终止插值
                if len(apath) > 0:
                    apath[-1].assign()     # 恢复到最后一个有效构型
                break

            # 7. 无碰撞：记录这一步
            apath.append(aq_after)

        # ========== 轨迹质量检验 ==========
        if len(apath) < num_intervals * 0.25:
            return None                    # 有效步太少，轨迹不可用

        # ========== 构建返回值 ==========
        at = Trajectory(apath)             # 手臂构型序列
        arm_cmd = Commands(                # 包装为可执行命令
            State(),
            savers=[BodySaver(robot.body)],
            commands=[at]
        )
        aq2 = apath[-1]                     # 最终手臂构型

        # 清理：恢复起始状态（避免污染后续 Stream 调用）
        pst1.assign()
        bq1.assign()
        aq1.assign()

        return (aq2, arm_cmd)              # 返回给 PDDLStream

    return fn
```

---

## 六、与拉门动作的核心区别

| 维度 | 拉门（`compute_pull_door_arm_motion`） | 转旋钮（`get_turn_knob_handle_motion_gen`） |
|------|----------------------------------------|---------------------------------------------|
| 基座 | **移动**（base trajectory `bt`） | **固定**（`bq1` 始终不变） |
| 手臂 | 基本固定（`aq1` 不变） | **旋转**（`wrist_roll` 跟随旋钮） |
| 碰撞检测对象 | 机器人基座 + 门 vs 障碍物 | 机器人手臂 vs 障碍物 |
| 轨迹插值对象 | 门关节角度 + 基座 (x, y, theta) | 门关节角度 + 手臂最后一个关节 |
| 返回值 | `(bq2, base_cmd, aq2, arm_cmd)` | `(aq2, arm_cmd)` |
| 物理本质 | 机器人整体平移跟踪圆弧运动 | 机器人原地用手腕旋转补偿 |

---

## 七、调试技巧

如果你在实现类似的 Stream 生成器，建议按以下顺序验证：

1. **先设 `teleport=True`**：跳过中间插值，直接跳到最终状态，验证 IK 和碰撞逻辑是否正确。
2. **开 `visualize=True`**：每步会在 PyBullet 中可视化夹爪模型，直观看到轨迹是否合理。
3. **检查 `num_intervals`**：如果碰撞频繁导致轨迹中断，可以尝试增加步数（更精细的插值）或减小步数（更快生成）。
4. **打印 `mapping` 字典**：`LINK_POSE_TO_JOINT_POSITION` 会在执行阶段用到，确保它正确映射了手臂构型 → 旋钮角度。
