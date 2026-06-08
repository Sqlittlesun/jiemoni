# MOS-SIM 修改日志

## 2026-06-01 - K1 第二版红蓝视觉资源

### 背景

在 2026-05-31 的 K1 红蓝队视觉 XML 基础上，重新制作并接入第二版机器人 visual setting，使红队和蓝队的颜色区分更加明显，便于在 MotrixSim WebView 和 MuJoCo 渲染中快速辨认队伍。

### 修改内容

- 更新 K1 红蓝队 visual XML 的资源来源：
  - red: `simulation/motrixsim/assets/robots/k1/K1_urdf-r/K1/K1.urdf`
  - blue: `simulation/motrixsim/assets/robots/k1/K1_urdf-b/K1/K1.urdf`
- 重新生成：
  - `simulation/motrixsim/assets/robots/k1/K1_22dof_red_visual.xml`
  - `simulation/motrixsim/assets/robots/k1/K1_22dof_blue_visual.xml`
- 保持原始 `K1_22dof.xml` 的 physics、joint、motor 和 collision 结构不变，仅更新 visual mesh 引用和对应材质显示效果。

### 验证结果

- 新版 red/blue visual XML 可以被 MuJoCo 加载。
- 渲染测试确认新版 URDF visual 的红蓝配色可以正常显示。
- 在 MOS-SIM 中使用上述 red/blue visual XML 时，队伍颜色区分比第一版更明显。

## 2026-05-31 - K1 红蓝队视觉模型与 MotrixSim 启动支持

### 背景

目标是在不改变原始 K1 仿真物理、关节、电机和碰撞行为的前提下，让 MOS-SIM 中红队机器人显示红色模型、蓝队机器人显示蓝色模型。

### 环境确认

- 按本分支 `README-启动步骤.md`，推荐环境名为：
  - `motrixsim0508`：运行 MotrixSim 仿真端和 Sim Manager。
  - `k2`：运行 Decider 决策端。
- 本次验证过程中曾复用本机 main 分支旧环境：
  - `mujoco312`：本机已有的 MuJoCo/Python 3.12 仿真环境。
  - `k1`：本机已有的 Decider/Python 3.8 环境。
- 上面两个旧环境名只是本机验证背景，不是新人安装或启动时应照抄的标准环境名。
- `motrixsim` 是 PyPI 包，安装后包含 `motrixsim-core`。
- 本地 K1 默认策略文件实际回退到 `simulation/motrixsim/assets/policies/k1_model_46000.pt`，因为默认优先查找的 `model_4700.pt` 和 `legged_gym/policy/booster_k1/model_4700.onnx` 当前不存在。

### 检查与结论

- 检查了同事提供的 K1 URDF/MJCF 资源：
  - `simulation/motrixsim/assets/robots/k1/K1_urdf_red/`
  - `simulation/motrixsim/assets/robots/k1/K1_urdf_bule/`
- 直接加载 URDF 会因为 MuJoCo mesh 路径解析问题失败。
- 同事提供的 `K1_skeleton.xml` 可以被 MuJoCo 加载，但它只有 12 个腿部 motor，和原始 `K1_22dof.xml` 的 22 motor 不一致。
- 物理对比显示新 skeleton 和旧 `K1_22dof.xml` 的质量基本一致，但 joint/motor 数量不同，且 collision/visual 结构不同。
- 因此选择保守方案：保留原始 `K1_22dof.xml` 的物理、碰撞、关节和 actuator，只替换 visual mesh。

### 生成的 K1 红蓝视觉 XML

新增：

- `simulation/motrixsim/assets/robots/k1/K1_22dof_red_visual.xml`
- `simulation/motrixsim/assets/robots/k1/K1_22dof_blue_visual.xml`
- `simulation/motrixsim/assets/robots/k1/generated_visuals_binary/`

生成脚本：

- `tools/k1_motrixsim/generate_k1_team_visual_xmls.py`

处理逻辑：

- 输入原始 `K1_22dof.xml`。
- 读取 red/blue URDF 中的 visual mesh。
- 转换 ASCII STL 到 binary STL cache，避免 MuJoCo 加载异常。
- 保留原始碰撞 geom，但将非 visual/collision 重叠部分设为透明，避免双层视觉 mesh 重叠。

### MotrixSim 代码修改

修改：

- `simulation/motrixsim/app/runtime_config.py`
- `simulation/motrixsim/app/multi_robot_sim.py`
- `simulation/motrixsim/app/sim_manager.py`
- `simulation/motrixsim/web/manager/index.html`

主要变化：

- 新增 CLI 参数：
  - `--red-robot-xml`
  - `--blue-robot-xml`
- Sim Manager API 新增：
  - `red_robot_xml`
  - `blue_robot_xml`
- Manager Web UI 新增对应输入框。
- 多机器人 scene 构建逻辑支持 red team 和 blue team 分别使用不同 robot XML。
- 合并 robot assets 时跳过重复命名 asset。
- 将 meshdir/assetdir 规范化为绝对路径，避免临时 scene XML 加载相对路径失败。

### 仓库内辅助脚本

位于：

- `tools/k1_motrixsim/`

包括：

- `generate_k1_team_visual_xmls.py`
- `step1_start_sim_manager.sh`
- `step2_start_decider_red0.sh`
- `step3_start_decider_blue0.sh`
- `optional_start_sim_runner_no_manager.sh`

### 启动方式

以下命令假设当前目录是 `MOS-SIM` 仓库根目录。

第一步，启动 Sim Manager：

```bash
tools/k1_motrixsim/step1_start_sim_manager.sh
```

打开 Manager 页面后，启动 K1 仿真时填写：

```text
robot_type: k1
team_size: 1
red_robot_xml: simulation/motrixsim/assets/robots/k1/K1_22dof_red_visual.xml
blue_robot_xml: simulation/motrixsim/assets/robots/k1/K1_22dof_blue_visual.xml
```

第二步，启动红队 0 号 Decider：

```bash
tools/k1_motrixsim/step2_start_decider_red0.sh
```

第三步，启动蓝队 0 号 Decider：

```bash
tools/k1_motrixsim/step3_start_decider_blue0.sh
```

如果不想通过 Manager UI，也可以直接启动 runner：

```bash
tools/k1_motrixsim/optional_start_sim_runner_no_manager.sh
```

简化顺序：

1. `step1_start_sim_manager.sh`
2. 在 Manager UI 填写 red/blue robot XML 并启动仿真
3. `step2_start_decider_red0.sh`
4. `step3_start_decider_blue0.sh`

推荐 red/blue XML：

- red: `simulation/motrixsim/assets/robots/k1/K1_22dof_red_visual.xml`
- blue: `simulation/motrixsim/assets/robots/k1/K1_22dof_blue_visual.xml`

### 验证结果

- 生成的 red/blue K1 XML 可以被 MuJoCo 加载。
- red + blue 多机器人 scene 可以被 MotrixSim 加载。
- 保留了原始 `K1_22dof.xml` 的 physics/joints/motors/collision 结构。
- 曾使用临时渲染脚本对比生成 MJCF visual 和同事原始 URDF visual；对应渲染缓存不作为提交内容。

### 提交注意事项

- 不提交 Python 运行缓存：
  - `__pycache__/`
  - `*.pyc`
- 当前 `.gitignore` 已包含 Python 缓存、日志、虚拟环境和编辑器文件规则。
