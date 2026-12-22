# Unitree G1 搬箱 MuJoCo 仿真验证指南（`GR00T-WholeBodyControl / decoupled_wbc`）

> 对应方案：**路线 2A（`Decoupled WBC` 预训练底座 + ZED 2i / 雷达感知 + 上层搬箱状态机）**  
> 适用机型：**Unitree G1（29-DoF）**  
> 目标物理场景：桌面高 `75.5 cm`，纸箱尺寸 `26.7 cm（长）× 22.5 cm（宽）× 9.5 cm（高）`，正面宽 `22.5 cm` 朝向机器人。

---

## 1. 仿真跑在哪里 & 为什么先跑仿真

- **运行位置**：**外部个人电脑 / 工作站（Ubuntu 22.04 x86_64 + NVIDIA GPU）**，**不是**跑在宇树 G1 机载 Orin 上，也不需要给真机上电或连网线。
- **核心价值**：`decoupled_wbc` 的 MuJoCo 仿真与真机共用**同一套控制主循环（`run_g1_control_loop.py`）**、**同一套 Unitree DDS 通信协议（`rt/lowstate` / `rt/lowcmd`）**以及**同一套 ROS2 控制话题（`ControlPolicy/upper_body_pose`）**。
- **切真机零迁移成本**：在外部 Ubuntu 22.04 电脑的 Docker 里把仿真跑顺后，插上网线连接 G1，在同一容器里把 `--interface sim` 改成 `--interface real` 即可直接控真机。

```text
[外部控制 PC: Ubuntu 22.04 + NVIDIA GPU (Docker 容器内)]

  box_carry_fsm.py (上层搬箱状态机 + 仿真模拟箱子位姿)
        │  发布 ROS2: ControlPolicy/upper_body_pose
        │  订阅 ROS2: G1Env/env_state_act / joint_safety_status
        ▼
  run_g1_control_loop.py (--interface sim, 50 Hz)
    ├─ 下半身 RL: GR00T-WholeBodyControl-Balance.onnx + Walk.onnx
    └─ 上半身:    InterpolationPolicy (平滑限速 + 可选重力补偿)
        │  Unitree DDS (回环网卡 lo, DOMAIN_ID=0, rt/lowcmd <-> rt/lowstate)
        ▼
  MuJoCo 物理引擎 (BaseSimulator, 200 Hz, 带虚拟吊绳与 3D 渲染窗口)
```

---

## 2. 前置条件检查清单

开始前在外部 **Ubuntu 22.04** 电脑上确认：

- [ ] **显卡与驱动**：`nvidia-smi` 正常输出，建议驱动版本 `>= 550`
- [ ] **Docker 与 GPU 透传**：已安装 Docker 及 `nvidia-container-toolkit`，当前用户在 `docker` 组（或使用 `sudo`）
- [ ] **Git LFS**：已安装 `git-lfs`（**必须**，否则 ONNX 模型权重仅为指针文件）
- [ ] **桌面显示（GUI）**：若需弹出 MuJoCo 3D 窗口，在宿主机桌面终端执行：
  ```bash
  xhost +local:docker
  ```
- [ ] **确认真机末端构型**：确认你的 G1 装的是 **Dex3 灵巧手**（默认 `--with-hands`）还是 **橡皮手 / 无灵巧手**（启动时加 `--no-with-hands`），仿真与真机保持一致。

---

## 3. 阶段一：环境搭建与 WBC 键盘冒烟测试（约 20~30 分钟）

**验收目标**：ONNX 模型完整加载、MuJoCo 窗口正常弹出、虚拟 G1 松开吊绳后能自主站稳并全向慢走。

### 3.1 拉取代码与模型权重

```bash
sudo apt update && sudo apt install -y git git-lfs
git lfs install

mkdir -p ~/Projects && cd ~/Projects
git clone https://github.com/NVlabs/GR00T-WholeBodyControl.git
cd GR00T-WholeBodyControl
git lfs pull
```

**关键核验**：检查预训练策略权重大小（正常应为数 MB，不能只有几百字节）：

```bash
ls -lh decoupled_wbc/sim2mujoco/resources/robots/g1/policy/
# 应看到：
#   GR00T-WholeBodyControl-Balance.onnx
#   GR00T-WholeBodyControl-Walk.onnx
```

### 3.2 拉取并启动官方预打包 Docker

```bash
cd decoupled_wbc
./docker/run_docker.sh --install --root
```

> 后续再次进入容器只需运行 `./docker/run_docker.sh --root`。

### 3.3 启动 MuJoCo 仿真主循环

在 Docker 容器终端内运行：

```bash
# 带 Dex3 灵巧手（默认）：
python decoupled_wbc/control/main/teleop/run_g1_control_loop.py \
    --interface sim \
    --upper-body-joint-speed 0.6

# 若为橡皮手 / 无灵巧手，追加 --no-with-hands：
python decoupled_wbc/control/main/teleop/run_g1_control_loop.py \
    --interface sim \
    --no-with-hands \
    --upper-body-joint-speed 0.6
```

- 仿真默认参数：`SIMULATOR=mujoco`、`INTERFACE=lo`、`DOMAIN_ID=0`、`SIMULATE_DT=0.005`（200 Hz）、`control_frequency=50`（50 Hz）、`ENABLE_ELASTIC_BAND=True`（开启虚拟吊绳）。

### 3.4 键盘手工验收

在启动主循环的终端窗口中按顺序按键测试：

| 按键 | 功能 | 预期现象 |
| :---: | :--- | :--- |
| `]` | 激活 WBC 策略 | 虚拟 G1 关节使能，姿态锁定准备站立 |
| `9` | 松开 / 拉起虚拟吊绳 | 虚拟 G1 落地并自主保持双足平衡不倒 |
| `w` / `s` | 前进 / 后退 | 步态稳健，方向正确 |
| `a` / `d` | 向左 / 向右横移 | 横移稳定不绊脚 |
| `q` / `e` | 左转 / 右转 | 原地转向平滑 |
| `1` / `2` | 升高 / 降低站高 | 身体平稳升降（桌面搬箱保持默认 `0.74 m` 即可） |
| `z` | 速度指令归零 | 迅速收敛为稳定原地站立 |
| `backspace` | 重置仿真环境（Viewer 窗口内） | 机器人复位回初始状态 |
| `o` | 停控 / 急停退出 | 策略立即安全退出 |

**阶段一通过标准**：
- [ ] 松开虚拟吊绳后站稳不倒，全向行走流畅
- [ ] 终端无持续刷屏的 `G1 Control Loop Missed` 延迟警告

---

## 4. 阶段二：上层搬箱状态机与 ROS2 接口联调（约 30 分钟，核心）

**验收目标**：不改仿真场景，用模拟箱子位姿替代 ZED 2i UDP 输入，把状态机逻辑、关节映射、速度方向与安全保护全部验证通过，提前清掉真机最危险的软件 Bug。

### 4.1 另开终端进入同一个容器

```bash
docker ps                      # 查看正在运行的 decoupled_wbc 容器名
docker exec -it <容器名> bash
```

### 4.2 核对 ROS2 控制接口契约

`run_g1_control_loop.py` 暴露的核心 ROS2 话题如下：

- **订阅（获取机器人状态与安全告警）**：
  - `G1Env/env_state_act`：实时关节位置 `q`、本机观测状态、时间戳
  - `ControlPolicy/lower_body_policy_status`：下肢策略是否已激活（`use_policy_action`）
  - `ControlPolicy/joint_safety_status`：关节安全监控状态（`joint_safety_ok`）
- **发布（驱动 WBC 执行行走与双臂动作）**：
  - 话题名：`ControlPolicy/upper_body_pose`
  - 消息字典格式（与 `wbc_policy_factory.py` 中 `InterpolationPolicy` 严格对应）：
    ```python
    goal = {
        "target_upper_body_pose": target_q_upper,  # np.ndarray，上肢目标关节角（弧度）
        "base_height_command": np.array([0.74]),   # 站高（米），75.5cm 桌面保持 0.74m 即可
        "navigate_cmd": np.array([vx, vy, vyaw]),  # 前进(m/s), 左移(m/s), 左转(rad/s)
    }
    ```

### 4.3 6 阶段状态机流转验证

在仿真中构造虚拟箱子目标（例如置于机器人前方 `X = 1.30 m, Y = +0.15 m, yaw = +5°`，并随机器人位姿更新相对观测），跑通完整状态机：

| 阶段 | 下半身 `navigate_cmd` | 上半身 `target_upper_body_pose` | 切换条件 |
| :--- | :--- | :--- | :--- |
| **1. `INIT`** | `[0, 0, 0]` | `home` | 记录起点 `(x0, y0, yaw0)`，连续收到 5 帧箱子位姿 |
| **2. `VISUAL_APPROACH`** | P 控制对准箱正面 `0.48 m`：<br>`vx ∈ [-0.15, 0.18]`<br>`vy ∈ [-0.10, 0.10]`<br>`vyaw ∈ [-0.25, 0.25]` | `home` | 连续 8 帧满足 `\|dX\| < 3 cm`、`\|dY\| < 2.5 cm`、`\|yaw\| < 4°` |
| **3. `FINAL_CREEP`** | 慢速直走补足最后 `10 cm`（`vx = 0.08 m/s`），到位停车稳住 `0.8 s` | `home` | 到位且静止满 `0.8 s` |
| **4. `GRASP_AND_LIFT`** | **`[0, 0, 0]` 严禁移动** | `pre_open` (2.0s) → `reach` (2.0s) → `clamp` (1.5s) → `lift_carry` (2.0s) | 到达 `lift_carry` 并稳住 `1.0 s` |
| **5. `BACKUP`** | 纯直退 `vx = -0.10 m/s`，退离 `0.35 m` | 保持 `lift_carry` | 退满 `0.35 m`（彻底离开桌沿） |
| **6. `RETURN_HOME`** | 原地转向朝向原点 → 慢速走回 `(x0, y0)` → 转回 `yaw0` → 停车 | 保持 `lift_carry`（等人工接箱后再松手） | 距原点 `< 10 cm` 且航向误差 `< 8°` |

### 4.4 阶段二 6 项必测清单（逐项打钩）

- [ ] **① 速度方向核对**：`+vx` 向前、`+vy` 向左、`+vyaw` 逆时针左转，走到箱前误差单调收敛不画龙。
- [ ] **② 上肢关节顺序与正负号（最关键）**：按顺序切 `home → pre_open → reach → clamp → lift_carry`，目视确认左右臂对称、不反拧、不撞胸、全程 `joint_safety_ok == True`。
- [ ] **③ 抬手重心扰动测试**：双臂前伸和抬高过程中，下肢平衡策略能稳稳托住，机身无剧烈前后仰。
- [ ] **④ 丢码与急停保护**：人为停止发送模拟箱子坐标，确认超过 `2.0 s` 后状态机自动发 `[0, 0, 0]` 停稳；任意阶段按 `o` 可瞬间退出。
- [ ] **⑤ 分阶段单步确认（`--step-by-step`）**：每个阶段切换前等待终端回车，确认交互节奏安全可控。
- [ ] **⑥ `±180°` 航向跨界测试**：重点观察 `BACKUP → RETURN_HOME` 原地掉头跨越 `+π / -π` 时，角度差是否做了 `wrap_angle` 归一化，不会绕大圈或原地抖动。

---

## 5. 阶段三（可选加分）：加入真实尺寸桌面与纸箱做物理夹起（约 20 分钟）

默认场景 `decoupled_wbc/control/robot_model/model_data/g1/scene_43dof.xml` 是空地。若希望在 MuJoCo 里看到**真实碰撞与把箱子夹离桌面**：

### 5.1 复制场景文件并添加桌面与纸箱

```bash
cp decoupled_wbc/control/robot_model/model_data/g1/scene_43dof.xml \
   decoupled_wbc/control/robot_model/model_data/g1/scene_box_carry.xml
```

在 `scene_box_carry.xml` 的 `<worldbody>` 内加入以下刚体（按你的真实测量尺寸 `75.5 cm` 桌面与 `26.7 × 22.5 × 9.5 cm` 纸箱配置）：

```xml
<!-- 75.5 cm 高桌面（顶面 z = 0.735 + 0.020 = 0.755 m） -->
<geom name="table_top" type="box"
      pos="1.48 0.0 0.735" size="0.35 0.60 0.02"
      rgba="0.35 0.22 0.12 1" friction="0.8 0.01 0.001"/>

<!-- 26.7 x 22.5 x 9.5 cm 纸箱（半尺寸：0.1335 x 0.1125 x 0.0475 m，底面贴合 0.755 m 桌面） -->
<body name="target_box" pos="1.30 0.10 0.8025">
  <freejoint name="box_freejoint"/>
  <geom name="box_geom" type="box"
        size="0.1335 0.1125 0.0475" mass="0.5"
        friction="1.0 0.01 0.001"
        rgba="0.76 0.60 0.38 1"/>
</body>
```

### 5.2 切换仿真场景并验证物理交互

在 `decoupled_wbc/control/main/teleop/configs/g1_29dof_gear_wbc.yaml` 中将 `ROBOT_SCENE` 临时修改为：

```yaml
ROBOT_SCENE: "decoupled_wbc/control/robot_model/model_data/g1/scene_box_carry.xml"
```

重启 `run_g1_control_loop.py --interface sim` 后重点观察 4 个物理细节：

- [ ] **不刮桌、不推飞箱子**：`pre_open → reach` 阶段双臂位于箱子两侧，未碰触桌面或纸箱侧面。
- [ ] **夹持力足够抬起**：`clamp` 较箱宽（`22.5 cm`）略微内收 `1~1.5 cm`，抬升 `lift_carry` 时箱子被稳定带离桌面 `≥ 12 cm` 且不滑落。
- [ ] **后退防撞桌角**：先纯后退 `0.35 m` 再开始原地转向，箱子边缘不扫到桌沿。
- [ ] **抱箱行走平衡**：整个 `BACKUP → RETURN_HOME` 过程中双足不踉跄、箱子不滑脱。

---

## 6. 哪些事情**不需要**在仿真里做（省时原则）

1. **不需要仿真 ZED 2i 相机画面和 ArUco 贴图**：真机上的 ZED 2i（ArUco + 无码双目 3D）已在实机验证 100% 检出；仿真里直接喂虚拟坐标或读取箱子真值位姿即可。
2. **不需要在仿真里死磕毫米级 `clamp` 关节角**：仿真和真机的手掌橡胶摩擦、纸箱弹性形变存在差异。仿真验收通过后，**上真机前务必用 `2_teach_arm_poses.py` 对着真实桌子和箱子手掰重录 5 个姿态**。

---

## 7. 仿真过关标准 & 切换真机检查表

**仿真过关标准**：在 MuJoCo 中连续 **3~5 次** 完整跑通 `走近 → 停稳 → 夹起 → 后退 → 回原位`，全程零摔倒、零关节安全告警。

过关后切换真机的最小改动步骤：

1. 控制 PC 网线直连 G1，设静态 IP `192.168.123.222/24`，验证 `ping 192.168.123.161` 与 `ping 192.168.123.164`。
2. G1 挂好龙门架保护绳，开机（紫灯）→ 遥控器 `L2 + B`（阻尼橙灯）→ `L2 + R2`（调试模式黄灯）。
3. 同一 Docker 容器内把启动参数从 `--interface sim` 改为 `--interface real`（其余参数保持不变）。
4. 两人配合就位：**一人手放键盘 `o`（软急停），一人手握遥控器 `L2 + B`（硬阻尼急停）**。
5. 真机走通前先核对两项实机差异：
   - 核实贴在箱子正面的 ArUco 纯黑正方形实测边长，填入 [config.json](../config.json) 的 `marker_size_m`；
   - 慢走时实测 `rt/odommodestate` 在调试模式下是否更新（若冻结，切换为 IMU 偏航角 + 速度积分，或 Livox Mid-360 里程计 / 起点 ArUco `ID=1` 视觉回原位）。

---

## 8. 常见问题速查（Troubleshooting）

| 现象 | 常见原因 | 处理方式 |
| :--- | :--- | :--- |
| MuJoCo 窗口打不开 / 报 `DISPLAY` 或 `GLFW` 错误 | 宿主机未开放 X11 权限 | 在宿主机执行 `xhost +local:docker` 后重进容器 |
| 加载 ONNX 报 `Protobuf parsing failed` 或模型损坏 | 未执行 `git lfs pull` | 宿主机安装 `git-lfs`，在仓库根目录重跑 `git lfs pull` |
| 容器退出后本地文件权限变成 `root` | 使用了 `--root` 启动容器 | 宿主机执行 `sudo chown -R $USER:$USER .` |
| 终端频繁打印 `G1 Control Loop Missed` | CPU 负载过高或 GPU 透传未生效 | 确认容器内 `nvidia-smi` 可见 GPU，关闭不必要的渲染窗口 |
| 启动后手臂乱甩或触发 `joint_safety_ok=False` | 关节数组顺序或 `with_hands` 配置不匹配 | 核对 `--with-hands` / `--no-with-hands`，通过 `robot_model` 动态按关节名映射索引，并将 `--upper-body-joint-speed` 压至 `0.5~0.6` |
