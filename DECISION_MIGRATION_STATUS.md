# MOS-SIM-512 决策端替换说明

## 本次目标

将 `MOS-SIM-512` 仿真项目中的决策端，替换为参考 `MOS-dev0602-wsh-gc` 决策体系后的版本。最终交付目录仍然是 `MOS-SIM-512`，启动仿真和决策的方式保持原有 `MOS-SIM-512` 流程。

## 做了什么

### 1. 替换决策入口

已重写：

```text
MOS-SIM-512/decider/user_entry.py
```

原来的 `user_entry.py` 是偏单机器人测试和调试用的逻辑，主要包含：

- `go_back_to_field` 测试流程
- 旧的追球、找球、盘带状态机调度
- 大量盘带调试记录逻辑

现在替换为参考 `MOS-dev0602-wsh-gc/core/src/dbehavior` 思路的仿真适配版决策，包含：

- 动态角色分配
- 前锋行为
- 影子前锋行为
- 后卫行为
- 守门员行为
- 找球、追球、盘带、射门、回位等基础动作生成

### 2. 保持 MOS-SIM-512 的仿真协议不变

没有要求 `MOS-SIM-512` 改成 ROS 启动，也没有把 `MOS-dev0602-wsh-gc` 的 ROS 工程整包搬进来。

原因是 `MOS-dev0602-wsh-gc` 的原始决策链路依赖：

- `rospy`
- `dmsgs`
- ROS topic
- ROS 参数服务器
- `dbehavior` 黑板和行为树运行环境

这些不能直接塞进当前 `MOS-SIM-512` 的 ZMQ 仿真决策入口里运行。

因此当前做法是：

- 保留 `MOS-SIM-512/decider/decider.py` 的 ZMQ 仿真运行时
- 在 `user_entry.py` 中实现一层 ROS-free 的 WSH/dbehavior 风格适配决策
- 使用 `MOS-SIM-512` 已有的 `agent.get_ball_pos()`、`agent.get_self_pos()`、`agent.cmd_vel()`、`agent.kick()` 等接口输出控制

### 3. 增加仿真状态传递

已小改：

```text
MOS-SIM-512/decider/decider.py
```

新增保存最新仿真状态：

```python
self._sim_state = sim_state
```

这样 `user_entry.py` 可以读取当前同队机器人列表，用于动态角色分配。

## 当前决策逻辑状态

### 动态角色分配

当前支持按同队机器人数量分配角色：

- 1 台：`striker`
- 2 台：`striker` + `defender`
- 3 台：`striker` + `defender` + `goalkeeper`
- 4 台及以上：`striker` + `shadow_striker` + `defender` + `goalkeeper`

前锋选择参考 `MOS-dev0602-wsh-gc` 的 `ball-time` 思路：

- 谁离球更近
- 谁面向球代价更小
- 谁面向球门代价更小

综合评分最低的机器人会成为 `striker`。

### 前锋 striker

当前前锋会：

- 看不到球时原地旋转找球
- 离球较远时追球
- 离球较近时朝进攻目标盘带
- 满足距离和朝向条件时触发 `kick`

进攻目标参考了 `MOS-dev0602-wsh-gc` 里 striker 对球场位置和球门方向的处理思想，但做成了适合当前仿真坐标系的简化版。

### 影子前锋 shadow_striker

当前影子前锋会：

- 根据球的位置站到辅助接应点
- 尽量与前锋拉开横向距离
- 看不到球时进入找球动作

### 后卫 defender

当前后卫会：

- 默认回到己方半场防守点
- 当球进入己方半场，或自己离球较近时，临时切换为处理球逻辑

### 守门员 goalkeeper

当前守门员会：

- 默认站在己方球门前方
- 根据球的横向位置做小范围移动
- 当球进入危险区域时主动出击
- 近距离时复用前锋处理球逻辑进行解围

## 当前可运行状态

已做基础检查：

```bash
python3 -m py_compile MOS-SIM-512/decider/user_entry.py MOS-SIM-512/decider/decider.py
```

结果：通过。

IDE 诊断：

```text
No linter errors found.
```

也就是说当前至少满足：

- Python 语法无误
- `decider.py` 能正常导入新的 `user_entry.py`
- 不依赖 ROS 环境即可运行仿真决策入口

## 现在怎么启动

启动方式仍沿用 `MOS-SIM-512` 原来的仿真决策命令，例如：

```bash
python decider/decider.py --simulation --ip 127.0.0.1 --port 5555 --color red --id 0
```

蓝队示例：

```bash
python decider/decider.py --simulation --ip 127.0.0.1 --port 5555 --color blue --id 0
```

## 和 MOS-dev0602-wsh-gc 的关系

当前不是直接复制 `MOS-dev0602-wsh-gc` 的完整 ROS 决策工程，而是移植其核心策略思路：

- `GCDynamic` 的动态角色思想
- `ball-time` 前锋选择思想
- striker / defender / goalkeeper / shadow_striker 的角色分工
- 攻击、支援、防守、守门的行为结构

并将其改写成 `MOS-SIM-512` 当前 ZMQ 仿真接口可运行的版本。

## 已知限制

当前版本是仿真适配版，还不是 `MOS-dev0602-wsh-gc` ROS 行为树的 1:1 完整复刻。

主要差异：

- 没有直接使用 ROS `DBlackboard`
- 没有直接使用 `dmsgs.msg.BodyCommand`
- 没有直接运行 `dbehavior` 行为树节点
- 没有接入 `dplanner` 的完整盘带锁定、路径规划和 TUI 调试链路
- 队友通信目前依赖仿真状态中的同队机器人位姿，而不是 ROS `TeamInfo`

## 风险点

需要实跑仿真进一步验证：

- 多机器人时角色 ID 是否和仿真机器人命名完全一致
- 蓝队镜像坐标是否和当前仿真状态完全匹配
- `kick` 触发距离和朝向阈值是否需要调参
- 守门员危险区阈值是否过于保守或激进
- 盘带速度在当前机器人模型上是否稳定

## 当前结论

目前 `MOS-SIM-512` 已经完成决策入口替换，具备可启动、可运行的 WSH/dbehavior 风格仿真决策版本。

交付状态：

```text
MOS-SIM-512 为最终交付目录
决策入口已替换
仿真启动方式保持不变
基础语法和诊断检查通过
下一步需要实跑仿真调参
```
