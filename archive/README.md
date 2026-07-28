# 测试与记录文件归档

本目录用于存放用户新增/测试/记录性质的文件（图片、视频、笔记、生成输出等）。
原始仓库文件、子模块以及核心代码脚本均不在此列。

## 目录结构

- `_deprecated/`: 已弃用的 DOVSG 观测输出（保留但不活跃）
- `motion_notes/`: motion 相关记录（Motion_notes）
- `tamp/`: TAMP 相关记录（TAMP_notes2）
- `manipulation/`: 旋钮操作相关记录（knob_turn_stream）
- `dovsg_observation/`: DOVSG 观测图像（observation.png）
- `demo/`: demo 输出 HTML/CSS

## 命名规则

- 文件名以两位序号前缀 `01_`、`02_` … 表示时间顺序。
- 文件名不含原始时间戳（如 `_t0000`）和多余帧编号。
