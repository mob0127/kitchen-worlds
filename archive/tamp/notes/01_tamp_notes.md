# TAMP_notes

## 核心循环：高层计划 + 低层验证

- 代码位置：PDDLStream 库内部，`pddlstream.algorithms.focused.solve_focused`

这个阶段是真正的 TAMP 核心。我们要把 FastDownward 作为“任务规划发动机舱”讲清楚。

### 1. FastDownward 发动任务规划

在 PAMP/PDDLStream 架构里，FastDownward 负责把高层的 PDDL 文本“翻译成符号搜索问题”，求“动作序列”。

它做的两件事：
- 把 PDDL 转成 SAS+ 格式，减少状态数量。
- 用启发式搜索在符号状态空间里找一条动作路径。

### 2. 为什么要把 PDDL 变成 SAS+？

PDDL 里的状态通常是很多布尔谓词，例如：
- `(HandEmpty)`
- `(AtPose milk p1)`
- `(Holding apple)`

如果直接搜索这些布尔变量，状态空间会非常大。
FastDownward 会把它们压缩成“多值变量”，例如：
- `HandStatus = {Empty, HoldingMilk, HoldingApple}`。

这一步叫做 SAS+ 翻译，它让任务规划更高效。

### 3. 删除效果启发式：FastDownward 的指南针

FastDownward 最经典的技巧是“删除效果启发式（Delete Relaxation）”。

它的意思是：在计算“离目标还有多远”时，假装动作的负面效果不存在。

例子：
- 真实世界：`pick(milk)` 会让手不再空。
- 松弛世界：假装你抓起牛奶后，手仍然可以继续抓其它东西。

这个假设不现实，但它能快速计算一个“乐观距离”，作为搜索的指南。

### 4. FastDownward 的搜索方法

FastDownward 常用两种搜索方式：
- **A* 搜索**：综合已走代价和启发值，追求更优计划。
- **GBFS（贪婪最佳优先）**：只看启发值，求解速度更快。

在 TAMP 里，我们更关心“先出一个可行草稿”，所以更像 GBFS。
它不是要求最优，只要求“有解”。

### 5. FastDownward 在 `solve_focused` 中的实际角色

在 `solve_focused` 中，FastDownward 做的是“乐观盲搜索”：
- 它假设所有 stream 都能成功。
- 它生成一个抽象计划草稿，例如：
  `[move_base(q0), pick(obj, p1, g1, q0), place(...)]`。

这里的 `q0`、`p1`、`g1` 只是符号变量，还没有真实值。

### 6. 什么时候交给底层 stream？

当 FastDownward 输出草稿后，`solve_focused` 会：
1. 提取草稿中需要的 stream 需求。
2. 调用对应 stream 去真实求解 IK、碰撞、轨迹。
3. 如果某个 stream 成功，则符号变量被真实结果替换。
4. 如果某个 stream 失败，则当前草稿被放弃。
5. 失败后，FastDownward 会重新搜索另一条草稿。

因此，`solve_focused` 的本质是：
- **FastDownward 提供草稿** → **Stream 验证草稿** → **失败则重搜**。
