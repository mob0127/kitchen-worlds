# kitchen-worlds 运动规划笔记

> 本文档整合了对 `kitchen-worlds` 项目代码库的深入分析，涵盖机器人本体配置、复杂动作执行机制、以及运动原语设计的相关内容。

---

## 0. 快速导读

### 0.1 机器人是怎么被加载到仿真里的

PR2 机器人的加载流程如下：首先由 `robot_builders.py` 调用 `create_pr2()` 把 `pr2_simplified.urdf` 加载进 PyBullet，接着 `set_pr2_ready()` 将主臂设为携带构型并张开夹爪、另一臂设为休息构型并闭合夹爪。之后 `PR2Robot` 类把它包装成带语义的对象，同时挂载头部相机。加载完成后，`pr2_utils.py` 中定义的 `PR2_GROUPS` 被用来索引关节组——例如 `'left_arm'` 对应 7 个关节名列表，`'base'` 对应 `[x, y, theta]`。运动规划器在 Stream 生成器里通过这些组名查询关节索引，再计算 IK 和轨迹。详见 [1.1 核心文件一览](#11-核心文件一览)、[1.2 各文件包含的具体内容](#12-各文件包含的具体内容)、[1.3 在运动规划中的使用方式](#13-在运动规划中的使用方式)。

### 0.2 一个复杂动作是怎么从符号层面落到物理层面的

以 PR2 拉门为例，整个流程是：PDDL 规划器输出符号序列 `grasp_handle → pull_handle → ungrasp_handle` → `pr2_agent.py` 的 `post_process()` 把每个符号步骤翻译成 `get_primitive_actions()` 里的离散动作 → `get_pull_door_handle_motion_gen()` 这个 Stream 生成器被调用，它执行 `compute_pull_door_arm_motion()`：把门关节从关闭位到打开位拆成 30 步，每一步先更新门关节角度，计算新把手位姿，再反向推出机器人基座该移动到哪（保持夹爪与把手相对位姿不变），同时做碰撞检测 → 最终返回基座轨迹 `bt` 和手臂轨迹 `at` → `apply_actions()` 逐帧调用 `MoveBaseAction`、`MoveArmAction` 和 `ChangeJointPosition` 在 PyBullet 中实际改变关节角度。详见 [2.1 动作层级概览](#21-动作层级概览)、[2.2 基座与手臂的协作：拉门动作](#22-基座与手臂的协作拉门动作)、[2.3 轨迹的生成与执行](#23-轨迹的生成与执行)。

### 0.3 抓取点是怎么选出来的

抓取采样分普通物体和门把手两类。对于普通物体，`get_hand_grasps()` 先算 AABB，在 6 个面外侧偏移 `grasp_length` 生成候选接触点，再尝试预定义的夹爪欧拉角组合。每个候选由 `check_cfree_gripper()` 验证三条准则：张开时不能碰障碍物、闭合后必须碰到目标物体、手指不能朝上。对于门把手，`get_handle_grasps()` 先通过链接名中的 "handle" 子串自动检测把手链接，沿把手长度方向采样 4 个高度，尝试 7 个基础旋转的两两组合（49 种），同样用碰撞验证筛选。详见 [3.3 抓取点的选取方式](#33-抓取点的选取方式)。

### 0.4 如果我想加一个 Push 动作，会遇到什么障碍

代码里目前**没有完整的 Push 动作**（PDDL 动作、Stream 生成器、原始动作映射全都没有），只有一个圆柱体推动的姿态原型 `get_cylinder_push()`。理论上可以复用现有代码栈：定义 PDDL 动作 → 写 `get_push_motion_gen()` 生成基座直线轨迹 → 在 Stream Map 和 `get_primitive_actions()` 中注册 → 用 `get_hand_grasps` 的侧面采样逻辑改接触点。真正的难点不在于轨迹生成，而在于**系统执行是开环的**：`apply_actions()` 默认 `check_collisions=False`，即使推倒了箱子也不会检测；即使开了碰撞检测，也只会检测几何重叠，不会检测"物体是否翻倒"。要让推动可靠，必须引入姿态异常检测和闭环重规划，这需要架构层面的改动。详见 [3.4 新增动作：Push 的实现路径](#34-新增动作push-的实现路径)、[3.5 关键限制：无法检测物体姿态异常](#35-关键限制无法检测物体姿态异常)。

---

## 1. 机器人本体与配置文件

### 1.1 核心文件一览

| 文件路径 | 作用 |
|-----------|------|
| `pybullet_planning/models/drake/pr2_description/urdf/pr2_simplified.urdf` | 几何与运动学本体（链接、关节、网格、运动极限） |
| `pybullet_planning/pybullet_tools/pr2_utils.py` | 语义关节组、工具坐标系、预设构型、抓取与相机参数 |
| `pybullet_planning/world_builder/robots.py` | `PR2Robot` / `SpotRobot` / `FEGripper` 类定义 |
| `pybullet_planning/world_builder/robot_builders.py` | 机器人实例化、URDF 加载、初始姿态设置、相机挂载 |
| `pybullet_planning/pybullet_tools/pr2_never_collisions.py` | 自身碰撞禁用链接对 |
| `pybullet_planning/pybullet_tools/pr2_primitives.py` | 运动原语数据类型：`Pose`、`Conf`、`Trajectory`、`Grasp`、`GripperCommand`、`Attach`、`Detach` |

### 1.2 各文件包含的具体内容

#### URDF（`pr2_simplified.urdf`，82 个关节）

- **链接（Links）**：`base_link`、`torso_lift_link`、`l_shoulder_pan_link`、`l_gripper_palm_link`、`l_gripper_tool_frame`、`head_pan_link`、`high_def_optical_frame` 等。
- **关节（Joints）**：类型（旋转 / 平移 / 固定）、父子链接关系、力矩/速度/位置极限。
- **基座移动**：Drake 将轮式基座简化为三个驱动关节 `x`、`y`、`theta`（平移 + 旋转），用于平面运动规划。
- **夹爪关节**：`l_gripper_l_finger_joint`、`l_gripper_r_finger_joint`、`l_gripper_l_finger_tip_joint`、`l_gripper_r_finger_tip_joint`（取消了 mimic 传动，四个关节独立驱动）。
- **视觉/碰撞网格**：`.obj` 格式，视觉和碰撞几何共用同一套网格。

#### `pr2_utils.py` — 语义配置层

```python
PR2_GROUPS = {
    'base': ['x', 'y', 'theta'],
    'torso': ['torso_lift_joint'],
    'base-torso': ['x', 'y', 'torso_lift_joint', 'theta'],
    'head': ['head_pan_joint', 'head_tilt_joint'],
    'left_arm': ['l_shoulder_pan_joint', ..., 'l_wrist_roll_joint'],   # 7自由度
    'right_arm': ['r_shoulder_pan_joint', ..., 'r_wrist_roll_joint'],  # 7自由度
    'left_gripper': ['l_gripper_l_finger_joint', ...],                 # 4个关节
    'right_gripper': ['r_gripper_l_finger_joint', ...],                # 4个关节
}

PR2_TOOL_FRAMES = {
    'left': 'l_gripper_tool_frame',
    'right': 'r_gripper_tool_frame',
    'head': 'high_def_optical_frame',
}

PR2_BASE_LINK = 'base_footprint'
TOOL_POSE = Pose(euler=Euler(pitch=np.pi/2))  # 工具坐标系相对于手掌的姿态

# 预设手臂构型
TOP_HOLDING_LEFT_ARM   = [0.677, -0.343, 1.2, -1.467, 1.242, -1.954, 2.223]
SIDE_HOLDING_LEFT_ARM  = [0.393, 0.333, 0.0, -1.522, 2.722, -1.219, -2.989]
REST_LEFT_ARM          = [2.135, 1.296, 3.75, -0.15, 10000, -0.1, 10000]
WIDE_LEFT_ARM          = [...]
CENTER_LEFT_ARM        = [...]
STRAIGHT_LEFT_ARM      = np.zeros(7)
COMPACT_LEFT_ARM       = [PI/4, 0, PI/2, -5*PI/8, PI/2, -PI/2, 5*PI/8]

# 抓取参数
GRASP_LENGTH = 0.0
MAX_GRASP_WIDTH = np.inf
SIDE_HEIGHT_OFFSET = 0.03

# 相机参数
PR2_CAMERA_MATRIX = get_camera_matrix(width=640, height=480, fx=772.55, fy=772.5)
MAX_VISUAL_DISTANCE = 5.0
MAX_KINECT_DISTANCE = 2.5
```

#### `robots.py` — 机器人行为本体

继承链：`Object` → `Robot` → `RobotAPI` → `MobileRobot` → `PR2Robot`

**`PR2Robot` 类级属性**：
```python
class PR2Robot(MobileRobot):
    arms = ['left']                    # 默认控制的手臂
    grasp_types = ['top', 'side']      # 支持的抓取类型
    joint_groups = ['left', 'right', 'base', 'base-torso']
    tool_from_hand = Pose(euler=Euler(math.pi/2, 0, -math.pi/2))
    cloned_finger_link = 7             # 克隆夹爪中用于检测抓取方向的手指链接索引
```

**关键方法**：
- `get_arm_joints(arm)` → 返回 7-DOF 手臂关节索引
- `get_gripper_joints(arm)` → 返回 4 个夹爪关节索引
- `get_attachment_link(arm)` → 返回 `l_gripper_tool_frame` 链接 ID
- `get_carry_conf(arm, grasp_type, g)` → 返回 `TOP_HOLDING_LEFT_ARM`
- `get_approach_vector(arm, grasp_type)` → 接近方向向量
- `get_tool_from_root(arm)` → 从手臂根链接到工具坐标系的变换
- `get_base_joints()` → `base`（3-DOF）或 `base-torso`（4-DOF）
- `randomly_spawn()` → 在 `spawn_range` 内随机生成基座位姿
- `check_reachability(body, state, ...)` → 检测机器人是否可达某物体

#### `robot_builders.py` — 实例化

```python
def create_pr2_robot(world, base_q=(0,0,0), DUAL_ARM=False, USE_TORSO=True,
                     custom_limits=BASE_LIMITS, ...):
    robot = create_pr2()                    # 将 URDF 加载到 PyBullet
    set_pr2_ready(robot, DUAL_ARM=DUAL_ARM) # 设置手臂初始构型
    set_group_conf(robot, 'base', base_q)   # 设置基座初始位姿

    robot = PR2Robot(robot, ...)            # 包装为 PR2Robot 对象
    world.add_robot(robot, ...)

    camera = Camera(robot, camera_frame=CAMERA_FRAME,
                    camera_matrix=CAMERA_MATRIX, max_depth=2.5)
    robot.cameras.append(camera)
    return robot
```

`set_pr2_ready()` 将主臂设为携带构型并张开夹爪，另一臂设为休息构型并闭合夹爪。

### 1.3 在运动规划中的使用方式

1. **PDDLStream 符号规划器**引用谓词如 `(AConf ?a ?q)`、`(BConf ?q)`、`(AtPosition ?o ?p)` — 这些映射到 `Conf` 和 `Position` 对象。
2. **Stream 生成器**（如 `get_ik_gen`、`get_pull_door_handle_motion_gen`）查询 `PR2Robot` 方法获取关节组并计算 IK / 基座运动。
3. **轨迹执行**使用 `PR2_GROUPS` 确定需要插值的关节：`base`（3-DOF）→ `MoveBaseAction`，`left_arm`（7-DOF）→ `MoveArmAction`。
4. **抓取采样**使用 `PR2_TOOL_FRAMES` 和 `TOOL_POSE` 在物体坐标系和夹爪坐标系之间做变换。
5. **碰撞检测**使用 `get_disabled_collisions(pr2)` 忽略 `pr2_never_collisions.py` 中定义的自身碰撞对。

### 1.4 目前支持的机器人

| 机器人 | 类名 | 文件 | 关键特征 |
|--------|------|------|----------|
| **PR2** | `PR2Robot` | `robots.py` | 移动操作机器人，7-DOF 手臂，平行夹爪，躯干升降，头部相机。默认且支持最完善。 |
| **Spot** | `SpotRobot` | `robots.py` | 四足移动基座配单臂（`hand`）。使用 `SPOT_TOOL_LINK`、`SPOT_CARRY_ARM_CONF`。 |
| **FEG**（飞行末端执行器夹爪） | `FEGripper` | `robots.py` | 自由飞行的 SE(3) 夹爪，无手臂/基座分离。用于简化 pick/place 测试。 |

> PR2 是主要机器人；Spot 和 FEG 支持有限（动作原语更少，运动生成器更简单）。

---

## 2. 复杂动作的实现机制

### 2.1 动作层级概览

系统采用 **4 层动作栈**：

```
第 4 层：PDDL 符号计划
    grasp_handle → pull_handle → ungrasp_handle
    │
    ▼
第 3 层：Stream 生成器（连续值）
    get_handle_grasp_gen → 采样抓取姿态
    get_ik_gen → 手臂 IK 解
    get_pull_door_handle_motion_gen → 基座 + 手臂轨迹
    │
    ▼
第 2 层：原始动作（离散状态转移）
    GripperAction、AttachObjectAction、MoveBaseAction、MoveArmAction、
    ChangeJointPosition、DetachObjectAction
    │
    ▼
第 1 层：PyBullet 物理引擎
    set_joint_position、set_joint_positions、create_attachment
```

### 2.2 基座与手臂的协作：拉门动作

拉门是代码库中最复杂的协调运动，需要**基座移动的同时手臂保持固定抓取**，因为门关节在旋转。

#### 核心函数：`compute_pull_door_arm_motion`

**文件**：`pybullet_tools/pr2_streams.py`（第 893 行）

**输入**：
- `a`：手臂名称（`'left'`）
- `o`：物体元组 `(body, joint)`
- `pst1`、`pst2`：起始和目标关节位置
- `g`：抓取姿态（`HandleGrasp`）
- `bq1`、`aq1`：起始基座和手臂构型

**算法**：

```python
for i in range(num_intervals):          # 默认 30 步
    # 1. 插值门关节位置
    value = (i+1)/num_intervals * (pst2.value - pst1.value) + pst1.value
    pst_after = Position((pst1.body, pst1.joint), value)
    pst_after.assign()                   # 在 PyBullet 中实际移动门

    # 2. 计算门移动后的新把手位姿
    new_pose = get_link_pose(o[0], handle_link)

    # 3. 计算维持抓取所需的夹爪位姿
    gripper_after = multiply(
        robot.get_grasp_pose(new_pose, g.value, body=o),
        invert(tool_from_root)
    )

    # 4. 以相同方式变换基座
    world_from_base = multiply(gripper_after, gripper_from_base)
    bq_after = pose_to_bconf(world_from_base, robot)

    # 5. 碰撞检测
    bq_after.assign()
    if collided(robot, obstacles):
        break                              # 轨迹无效

    bpath.append(bq_after)                # 保存基座轨迹路点
    apath.append(aq_after)                # 手臂轨迹（此变体中固定）
```

**核心思路**：算法保持**手臂构型固定**（`aq_after = aq1`），只移动**基座**来跟踪把手。基座位姿通过将夹爪位姿变化视为刚体变换，并将相同变换应用到基座来计算。

#### 变体：`get_pull_door_handle_with_link_motion_gen`

**文件**：`pybullet_tools/pr2_streams.py`（第 1033 行）

此变体扩展了上述功能，额外跟踪一个**随门关节移动的链接位姿**（`l, pl1`），例如门板本身。它返回一个额外的 `LinkPose` 对象：

```python
pl2 = LinkPose(l, get_link_pose(l[0], l[-1]),
               joint=pst2.joint, position=pst2.value)
```

这用于当其他物体附着在移动链接上时，在符号状态中同步更新它们的位姿。

#### 旋钮转动变体：`get_turn_knob_handle_motion_gen`

**文件**：`pybullet_tools/pr2_streams.py`（第 1069 行）

旋钮转动时基座固定，仅**手臂运动**：

```python
# 只改变最后一个手臂关节（腕部旋转）以跟随旋钮旋转
aconf_after = list(aq1.values)
aconf_after[-1] -= change    # 偏移量为关节旋转量
aq_after = Conf(aq1.body, aq1.joints, aconf_after)
```

每步更新手臂构型后**进行碰撞检测**。

### 2.3 轨迹的生成与执行

1. **Stream 生成器**生成基座（`bt`）和手臂（`at`）的 `Trajectory` 对象：
   ```python
   bt = Trajectory(bpath)   # Conf 对象列表
   at = Trajectory(apath)
   base_cmd = Commands(State(), savers=[BodySaver(robot)], commands=[bt])
   arm_cmd = Commands(State(), savers=[BodySaver(robot)], commands=[at])
   ```

2. **`post_process()`** 将 PDDL 计划步骤转换为原始动作：
   ```python
   new_commands = [Simultaneous(commands=[bt, at, dt])]
   ```
   其中 `dt` 是门关节轨迹。

3. **`apply_actions()`** 逐帧执行原始动作：
   - `MoveBaseAction` → `set_joint_positions(robot, base_joints, conf.values)`
   - `MoveArmAction` → `set_joint_positions(robot, arm_joints, conf.values)`
   - `ChangeJointPosition` → `set_joint_position(body, joint, value)`

4. **`LINK_POSE_TO_JOINT_POSITION`**：全局字典，缓存基座构型 → 关节位置的映射，用于执行时同步动画门关节与基座运动。

---

## 3. 现有动作与新增动作

### 3.1 现有原始动作

**文件**：`world_builder/actions.py`

| 动作类 | 功能 |
|--------|------|
| `TeleportAction` | 瞬间设置机器人位姿（仅调试） |
| `MoveAction` / `DriveAction` / `TurnAction` | 带速度裁剪的增量式基座移动 |
| `MoveArmAction` | 将手臂关节位置设为某个 `Conf` |
| `MoveBaseAction` | 将基座关节位置设为某个 `Conf` |
| `GripperAction` | 张开/闭合夹爪到指定位置或开合度 |
| `AttachObjectAction` | 在夹爪和物体之间创建附着约束 |
| `DetachObjectAction` | 移除附着，可选重新附着到支撑面上 |
| `ChangeJointPosition` | 设置关节物体的关节位置 |
| `ChangePositions` | 设置 `Position` 对象的值 |
| `JustClean` / `JustCook` / `JustSeason` / `JustServe` | 符号状态变化（无物理效果） |

### 3.2 现有 PDDL 动作

**文件**：`pddl/pr2_domain_pigi.pddl`

| 动作 | 前提条件 | 效果 |
|------|----------|------|
| `move_base` | `CanMove`、`BaseMotion ?q1 ?t ?q2` | `AtBConf ?q2`，代价 +1 |
| `pick` | `Kin`、`AtPose`、`HandEmpty` | `AtGrasp`、`Picked`，代价 +1 |
| `place` | `Kin`、`AtGrasp` | `AtPose`、`HandEmpty`，代价 +1 |
| `grasp_handle` | `Joint`、`HandEmpty`、`KinGraspHandle` | `AtHandleGrasp`、`CanPull` |
| `pull_handle` | `Joint`、`CanPull`、`AtHandleGrasp`、`KinPullDoorHandle` | `AtPosition ?o ?p2`、`CanUngrasp`，代价 +1 |
| `ungrasp_handle` | `AtHandleGrasp`、`CanUngrasp`、`KinUngraspHandle` | `GraspedHandle`、`HandEmpty`、`CanMove` |
| `just-clean` / `just-cook` / `just-serve` | `HandEmpty`、`CanMove` | `Cleaned` / `Cooked` / `Served` |

**推导谓词**：
- `OpenedJoint ?o` ← 存在 `?pstn`：`Joint ?o` ∧ `AtPosition ?o ?pstn` ∧ `IsOpenedPosition ?o ?pstn`
- `ClosedJoint ?o` ← 类似，使用 `IsClosedPosition`
- `Holding ?a ?o` ← 存在 `?g`：`Arm ?a` ∧ `Grasp ?o ?g` ∧ `AtGrasp ?a ?o ?g`

### 3.3 抓取点的选取方式

#### 普通物体（如牛奶瓶）

**文件**：`pybullet_tools/bullet_utils.py`（`get_hand_grasps`，第 1325 行）

1. 计算物体的 AABB（轴对齐包围盒）
2. 在 6 个面外侧生成候选接触点，沿面法线方向偏移 `grasp_length`
3. 对每个面尝试预定义的夹爪朝向（`rots` 字典中的欧拉角组合）
4. 用 `check_cfree_gripper` 验证每个候选：
   - **准则 1**：张开夹爪时**不能**与障碍物碰撞
   - **准则 2**：闭合夹爪后**必须**与目标物体碰撞
   - **准则 3**：手指**不能**朝上（启发式）
5. 可选：`length_variants=True` 沿最长维度滑动抓取点生成更多变体
6. 抓取数据库缓存：同一模型实例复用 JSON 中已计算的抓取

#### 门把手

**文件**：`pybullet_tools/pr2_streams.py`（`get_handle_grasps`，第 54 行）

1. 通过 `get_handle_link()` 自动检测把手链接（启发式：搜索含 "handle" 的链接名）
2. 计算把手链接的 AABB
3. 沿把手最长维度采样 4 个高度
4. 尝试 7 个基本旋转及其两两组合（共 49 种朝向）
5. 用 `check_cfree_gripper` 验证
6. 结果缓存到 `handle_grasps.json`

### 3.4 新增动作：Push 的实现路径

#### 现有基础

代码中有一个**圆柱体推动**原型：`pybullet_tools/pr2_utils.py`（第 394 行）

```python
def get_cylinder_push(body, theta, under=False, body_quat=unit_quat(),
                      tilt=0., base_offset=0.02, side_offset=0.03):
    center, (diameter, height) = approximate_as_cylinder(body, ...)
    # 侧面接触点
    translate_x = Pose(point=[-diameter/2 - side_offset, 0, 0])
    # 高度靠近底部
    translate_z = Pose(point=[0, 0, -height/2 + base_offset])
    # 方向由 theta 控制
    rotate_x = Pose(euler=Euler(yaw=theta))
    return multiply(tilt_gripper, translate_x, translate_z, rotate_x, ...)
```

但**没有 PDDL 动作**、**没有 Stream 生成器**、**没有运动原语**来实现通用推动。它仅作为圆柱体的抓取姿态生成器存在。

#### 实现步骤

**步骤 1：定义 PDDL 动作**

```lisp
(:action push
  :parameters (?a ?o ?p1 ?p2 ?g ?q1 ?q2 ?t)
  :precondition (and (Arm ?a) (Movable ?o) (Grasp ?o ?g)
                     (AtPose ?o ?p1) (AtBConf ?q1) (HandEmpty ?a)
                     (PushMotion ?a ?o ?p1 ?p2 ?g ?q1 ?q2 ?t))
  :effect (and (AtPose ?o ?p2) (AtBConf ?q2) (not (AtPose ?o ?p1))
               (not (AtBConf ?q1)) (increase (total-cost) 1)))
```

**步骤 2：实现 Stream 生成器**（`pr2_streams.py`）

```python
def get_push_motion_gen(problem, collisions=True, ...):
    def fn(arm, obj, pose1, pose2, grasp, bq1):
        # 1. 计算物体侧面的接触姿态
        # 2. 计算夹爪可达的基座位姿
        # 3. 从 bq1 到 bq2 规划基座直线轨迹（沿推动方向）
        # 4. 每步碰撞检测
        # 5. 返回 (bq2, base_trajectory)
        ...
    return fn
```

**步骤 3：加入 Stream Map**（`pr2_agent.py`）

```python
'plan-base-push': from_fn(get_push_motion_gen(p, collisions=c, **tc))
```

**步骤 4：添加原始动作映射**（`world_builder/actions.py`）

```python
elif name == 'push':
    a, o, p1, p2, g, q1, q2, t = args
    new_commands = get_traj(t)  # 基座运动
```

**步骤 5：计算推动接触点**

复用 `get_hand_grasps` 逻辑但修改准则：

| 方面 | 抓取（Grasp） | 推动（Push） |
|------|--------------|-------------|
| 接触位置 | 物体顶面或侧面 | 仅侧面 |
| 夹爪状态 | 闭合（必须与物体碰撞） | 闭合但**较松**（或张开，取决于设计） |
| 碰撞检测准则 1 | 张开夹爪不与障碍物碰撞 | 相同 |
| 碰撞检测准则 2 | 闭合夹爪**必须**与目标物体碰撞 | 闭合夹爪**必须**与目标物体碰撞（以施加力） |
| 碰撞检测准则 3 | 手指不朝上 | 手指水平（沿推动方向） |
| 轨迹 | 手臂移动到抓取点，基座基本不动 | 基座沿推动方向移动，手臂固定 |

```python
def get_push_poses(body, direction_theta, side_offset=0.03):
    center, extent = approximate_as_prism(body)
    w, l, h = extent
    # 侧面接触
    contact = (w/2 + side_offset, 0, 0)
    # 夹爪水平，正对物体
    rot = Euler(yaw=direction_theta, pitch=0, roll=0)
    return Pose(point=contact, euler=rot)
```

#### 难度评估

| 任务 | 难度 | 原因 |
|------|------|------|
| PDDL 动作定义 | ⭐ 低 | 遵循现有模式 |
| 推动运动的 Stream 生成器 | ⭐⭐ 中 | 类似基座运动规划，但需建模物体滑动 |
| 接触点计算 | ⭐⭐ 中 | 复用 `get_hand_grasps` + 修改 `check_cfree_gripper` 准则 |
| 推动过程中的碰撞检测 | ⭐⭐⭐ 难 | 需同时检测机器人-障碍物和物体-障碍物 |
| **物体在推动中的稳定性** | ⭐⭐⭐⭐⭐ **很难** | 见 3.5 节 |

### 3.5 关键限制：无法检测物体姿态异常

**这是实现可靠推动的最大障碍**。

当前 `apply_actions()` 是**开环执行**：

```python
def apply_actions(problem, actions, ..., check_collisions=False, ...):
    """ 执行整个计划 ... 没有观测/重规划 """
    while i < len(actions):
        action = actions[i]
        state_event = action.transition(state_event.copy())   # 盲目执行
        if check_collisions:
            result = collided(body, obstacles, ...)
            if result:
                return result    # 只能检测几何重叠，无法检测姿态异常
        wait_for_duration(time_step)
        i += 1
```

**这对推动意味着什么**：

- 推箱子时箱子**翻倒**了，`collided()` **不会**将其判定为失败（除非翻倒的箱子与其他物体重叠）。
- 推瓶子时瓶子**以意外角度滚开**，系统没有反馈回路来察觉。
- 执行过程中**没有视觉观测**。系统无法检查"物体是否仍然直立"。

**要让推动变得鲁棒，需要增加**：

1. **步进后姿态验证**：推动过程中的每步 `MoveBaseAction` 后，检查物体朝向是否仍在预期范围内（例如物体局部 z 轴仍指向世界 z 轴上方）。

   ```python
   def is_upright(body, threshold=0.9):
       # 检查物体局部 z 轴是否仍与世界 z 轴对齐
       R = get_matrix_from_quat(get_pose(body)[1])
       return R[2, 2] > threshold   # dot(world_z, object_z)
   ```

2. **物体轨迹跟踪**：如果物体偏离预期推动轨迹超过阈值，中止并重规划。

3. **物理感知规划**：PyBullet 使用刚体物理引擎。推动本质上是接触丰富且非确定性的。当前运动规划器（插值 + 碰撞检测）假设准静态运动。对于推动，可能需要：
   - 执行时使用更小的 `time_step`
   - 多次仿真推演检查稳定性
   - 柔顺控制（而非纯位置控制）

4. **视觉反馈回路**：每步推动后重新渲染场景，将物体位姿与预期比较。这需要较大的架构改动（当前 `apply_actions` 没有相机反馈）。

### 3.6 总结：Push 动作的可行性

| 组件 | 现状 | 工作量估算 |
|------|------|-----------|
| PDDL 域扩展 | 未完成 | ~1-2 小时 |
| 推动抓取/接触姿态生成器 | 部分完成（`get_cylinder_push`） | ~1 天泛化 |
| 推动的基座运动生成器 | 未完成 | ~2-3 天 |
| 推动过程中的碰撞检测 | 部分完成（基座运动检测存在） | ~1 天适配 |
| **物体稳定性检测** | **未完成，架构上困难** | **~1-2 周** |
| **失败时的闭环重规划** | **未完成，架构上困难** | **~2-4 周** |

> **结论**：将推动动作加入符号规划器并生成推动轨迹是**中等工作量**（复用现有基座运动和抓取采样代码）。让推动**可靠**是**困难的**，因为当前系统本质上是开环的，无法检测或恢复物体姿态异常。

---

## 附录：关键函数速查表

| 用途 | 函数 | 文件 | 行号 |
|------|------|------|------|
| 加载 PR2 URDF | `create_pr2()` | `pybullet_tools/pr2_problems.py` | — |
| 构建 PR2 机器人 | `create_pr2_robot()` | `world_builder/robot_builders.py` | 44 |
| 设置初始姿态 | `set_pr2_ready()` | `world_builder/robot_builders.py` | 29 |
| 获取手臂关节 | `get_arm_joints(robot, arm)` | `pybullet_tools/pr2_utils.py` | 229 |
| 获取夹爪关节 | `get_gripper_joints(robot, arm)` | `pybullet_tools/pr2_utils.py` | 257 |
| 设置关节组构型 | `set_group_conf(robot, group, positions)` | `pybullet_tools/pr2_utils.py` | 213 |
| 生成物体抓取 | `get_hand_grasps(world, body, ...)` | `pybullet_tools/bullet_utils.py` | 1325 |
| 验证抓取碰撞 | `check_cfree_gripper(grasp, world, ...)` | `pybullet_tools/bullet_utils.py` | 1499 |
| 生成把手抓取 | `get_handle_grasps(body_joint, ...)` | `pybullet_tools/pr2_streams.py` | 54 |
| 生成把手抓取 Stream | `get_handle_grasp_gen(problem, ...)` | `pybullet_tools/general_streams.py` | 729 |
| 规划拉门运动 | `compute_pull_door_arm_motion(...)` | `pybullet_tools/pr2_streams.py` | 893 |
| Stream：拉门运动 | `get_pull_door_handle_motion_gen(...)` | `pybullet_tools/pr2_streams.py` | 1007 |
| Stream：带链接跟踪的拉门 | `get_pull_door_handle_with_link_motion_gen(...)` | `pybullet_tools/pr2_streams.py` | 1033 |
| Stream：旋钮转动 | `get_turn_knob_handle_motion_gen(...)` | `pybullet_tools/pr2_streams.py` | 1069 |
| PDDL 计划后处理 | `post_process(problem, plan, ...)` | `pybullet_tools/pr2_agent.py` | 274 |
| PDDL → 原始动作 | `get_primitive_actions(action, world, ...)` | `world_builder/actions.py` | 635 |
| 执行动作序列 | `apply_actions(problem, actions, ...)` | `world_builder/actions.py` | 447 |
| 打开关节 | `open_joint(body, joint, ...)` | `pybullet_tools/bullet_utils.py` | 959 |
| 关闭关节 | `close_joint(body, joint)` | `pybullet_tools/bullet_utils.py` | 982 |
| PDDL 域定义 | `pr2_domain_pigi.pddl` | `pybullet_planning/pddl/` | — |
| 物体本体 | `Object`、`Door`、`Drawer`、... | `world_builder/entities.py` | — |
