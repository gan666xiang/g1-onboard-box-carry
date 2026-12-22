# Unitree G1 Onboard Autonomous Box-Carrying System (`g1-onboard-box-carry`)

![Platform](https://img.shields.io/badge/Platform-Unitree%20G1%20(29--DoF)-blue)
![Compute](https://img.shields.io/badge/Onboard-Jetson%20Orin%20NX-76b900)
![Middleware](https://img.shields.io/badge/Middleware-CycloneDDS%20%2B%20ROS1%20UDP%20Bridge-orange)
![Sensors](https://img.shields.io/badge/Sensors-ZED%202i%20%2B%20Livox%20Mid--360%20%2B%20Dex3--1-purple)

面向 **Unitree G1（29-DoF，3-DoF 主动腰部 + 双 Dex3-1 7-DoF 灵巧手）** 的纯机载全自动桌面搬箱闭环系统。**零强化学习训练、无需外部 PC、无需 Docker**，直接运行于机载 **NVIDIA Jetson Orin NX**，在原厂高阶运控模式（`FSM_ID = 501`）下实现 **“视觉/激光融合全向动态跟踪 → 双臂+灵巧手稳态夹取 → 厘米级激光定位抱箱回原位 → 安全释放回位”** 完整实机闭环。

> 📖 完整实机调试演进、18 个高频工程深坑排障与 7 层通信协议复盘请参阅：[docs/TECHNICAL_REVIEW.md](docs/TECHNICAL_REVIEW.md)

---

## 🎬 实机全自动搬箱闭环演示

> 点击下方播放器即可在线观看实机端到端全流程（相机 + 原始 Mid-360 点云融合跟踪 → 17 关节锁腰 + 双 Dex3-1 夹取 → 厘米级激光定位抱箱回原位）：

https://github.com/user-attachments/assets/160bfaf4-6b71-4853-afd4-bf9f7fdff6ac

---

## 实机闭环实测指标

| 能力模块 | 技术方案 | 实机验证指标 |
| :--- | :--- | :--- |
| **近距融合跟踪与箱面正对** | ZED 2i 双目/ArUco（远距）+ 原始 `/livox/lidar` 点云箱顶前沿提取（近距 `<0.45 m`）+ 箱面法线虚拟横偏 | 稳停精度 **`X = 0.27~0.29 m`**、**`Y ≈ 0.00 m`**、箱面法线偏差 **`+3.7°~5.3°`**，近距稳定 `100~122 pts/frame` 无超时无震荡 |
| **双臂 + 灵巧手稳态夹取** | `rt/arm_sdk` 17 关节同步控制（含三轴腰 `kp=220` + `-0.035 rad` 后仰补偿）+ 双 Dex3-1 独立控制 + 宽距 6 步慢夹 | 夹取全程腰部 `Waist(R, P)` 稳在 **`±0.1°`**；62 s 抱箱行走全程 **`IMU roll ≤ ±2.4°`**，零塌腰、零掉阻尼 |
| **抱箱回原位闭环导航** | Livox Mid-360 FAST-LIO2 全局定位（UDP 桥）+ 纯纵向退离 + 掉头正走 + Phase C 防自绊斜向矢量闭合 | 终点位置误差 **`4.1 ~ 5.0 cm`**、航向误差 **`2.8° ~ 3.7°`**（消除腿部里程计 `30~80 cm` 滑移漂移） |
| **底层通信与实时稳定性** | `20 Hz rt/lf/lowstate` + Dex3 按需 `Read()` + 短租期 `SetVelocity` RPC + 50 Hz `rt/arm_sdk` CRC32 | 解决 2100 Hz 回调抢占 Python GIL 导致的 40% RPC 丢包，压测恢复 **100% 零丢包** |

---

## 系统架构与控制数据流

### 1. 混合执行控制架构（43 执行器协同）

```mermaid
flowchart TB
    subgraph ORIN["机载 Jetson Orin NX"]
        PERC["感知与融合层\nvision.py (ZED 2i V4L2)\nlidar_pose_bridge.py (ROS1 Mid-360)"]
        FSM["全自动任务状态机\n8_auto_box_carry.py / 6_follow_and_carry.py"]
        LOCO["行走与里程计封装\nloco_odom.py"]
        ARM["50Hz 上肢与灵巧手控制\narm_controller.py"]
    end

    subgraph MB["G1 运动控制主控板"]
        SPORT["原厂高阶运控 (FSM 501)\n下肢步态规划与动态平衡"]
        BLEND["固件权重融合器\nu = (1-w)*u_factory + w*u_arm_sdk"]
    end

    subgraph ACT["机器人 43 执行器"]
        LEGS["下肢 12 关节 (0..11)"]
        UPPER["三轴腰 + 双臂 17 关节 (12..28)"]
        HANDS["双 Dex3-1 灵巧手 14 关节"]
    end

    PERC -- "UDP 127.0.0.1:18765/18766 (JSON)" --> LOCO
    PERC --> FSM
    FSM -- "(vx, vy, vyaw)" --> LOCO
    FSM -- "6步轨迹 / 柔和夹持刚度 / 手指位姿" --> ARM

    LOCO -- "CycloneDDS RPC (API 7105 SetVelocity)" --> SPORT
    ARM -- "CycloneDDS Pub @ 50Hz: rt/arm_sdk (CRC32)" --> BLEND
    ARM -- "CycloneDDS Pub @ 50Hz: rt/dex3/{l,r}/cmd" --> HANDS

    SPORT -- "500Hz+ 闭环力矩" --> LEGS
    SPORT -- "u_factory" --> BLEND
    BLEND --> UPPER
```

### 2. 五阶段端到端任务状态机

```mermaid
stateDiagram-v2
    [*] --> Stage1_Init : 自检 FSM 501 / BMS / 自动拉起 Mid-360 LIO
    Stage1_Init --> Stage2_Track : 记录起点 (x0, y0, yaw0)
    Stage2_Track : 阶段2 视觉+原始Mid-360融合动态跟踪\n远距ArUco IPPE消歧 -> 近距<0.45m无缝切原始点云\n近距vy/vyaw解耦 + 箱面法线正对 + 施密特滞回稳停
    Stage2_Track --> Stage3_Grasp : 停稳 FSM_MODE==0 满 1.0s
    Stage3_Grasp : 阶段3 17关节锁腰 + 6步宽距慢夹\n闭手宽距抬臂 -> 张指 -> pre_open -> reach -> 柔性clamp -> lift_carry
    Stage3_Grasp --> Stage4_Return : 抱起静态安全复核
    Stage4_Return : 阶段4 厘米级激光定位抱箱回原位\n4a 纯纵向直线后退0.35m -> 4b 掉头正走 -> Phase C 防自绊斜向闭合
    Stage4_Return --> Stage5_Release : 到达终点 (<=5cm, <=4deg)
    Stage5_Release : 阶段5 安全释放与收臂\n倒计时接箱 -> 宽距张臂 -> 先闭Dex3手指 -> 慢速回home -> 平滑退权
    Stage5_Release --> [*]
```

---

## 五大核心工程突破

1. **原厂 `FSM 501` 下 17 关节全腰锁刚度与重心俯仰补偿（解决“抬臂瞬间腿软进阻尼”）**
   - 29-DoF G1 在 `FSM 501` 下解锁 3 自由度腰部，若 `rt/arm_sdk` 漏发 `WaistRoll(13)/WaistPitch(14)` 会默认发送 `kp=0` 导致瞬间塌腰触发跌倒保护。本工程完整下发 `12~28` 共 17 关节（`mode=1, mode_machine=5`），并将腰部 `Roll/Pitch` 锁至 `kp=220, kd=4.0` 且在抬臂期间叠加 `-0.035 rad` 微后仰补偿，彻底抵消 ~9 N·m 悬臂力矩。
2. **Python GIL 并发治理（解决 `LocoClient` RPC 40% 随机超时）**
   - 实测发现高频 `500 Hz rt/lowstate` + `2×800 Hz rt/dex3/*/state` 回调（>2100 次/秒 C→Python 回调）会打满 GIL 导致同步 RPC 返回 `3104` 超时。重构为 `20 Hz rt/lf/lowstate` + Dex3 按需 `Read()` + 50 Hz 控制环内零同步 RPC，RPC 压测恢复 10/10 零丢包。
3. **ZED 2i 视觉 + 原始 Mid-360 点云 + FAST-LIO2 三层近距融合（攻克 `<0.45 m` 下沿视野与 `/body_cloud` 盲区）**
   - ZED 2i 固连俯角 `17.66°` 在近距必然丢失低位箱体，而 FAST-LIO2 发布的 `/body_cloud` 存在 `0.58 m` 球形盲区会导致错抓桌面。桥接节点直接订阅原始 `/livox/lidar`（`CustomMsg`，盲区仅 `0.10 m`），每帧动态估计桌面高度 `z_table` 并提取严格高于桌面 `7 cm` 的箱顶前沿切片点云，同时在线标定 `dx_bias` 与箱面法线正对。
4. **抱箱终段防自绊斜向矢量规控（基于逐帧 CSV 波形根因定位）**
   - 通过 17 维遥测 CSV 定位出抱箱终段 7/7 次右脚内收自绊均源于 `vx=0` 的纯左横移。在 Phase C 改为等比例斜向矢量收敛，并加入**防绊脚错步保护**（横移时强制混入 `±0.08 m/s` 纵向步幅）与 `+4.5 cm` `CLOSE-HOLD` 滞回。
5. **双 ROS 零依赖进程隔离与面向本地 WBC 的松耦合设计**
   - ROS 1 Noetic（Mid-360 + FAST-LIO2）与主控 Python（CycloneDDS / OpenCV）通过 `127.0.0.1:18765/18766` 本地 UDP JSON 解耦，彻底隔离库冲突；整套感知、融合、灵巧手与状态机占工程 80%+，未来迁移至调试模式（`L2+R2`）本地 WBC 时可直接无缝复用。

---

## 目录结构

```text
g1-onboard-box-carry/
├── config.json                 # 相机内外参示例、ArUco/StereoBox阈值、导航参数与示教关节位姿
├── vision.py                   # ZED 2i V4L2采集 + ArUco IPPE物理法线消歧 + StereoSGBM无码3D兜底
├── lidar_pose_bridge.py        # ROS1 Mid-360 FAST-LIO2位姿 + 原始/livox/lidar箱顶前沿提取 + UDP双工桥
├── loco_odom.py                # LocoClient短租期封装 + Mid-360自动拉起 + backup_straight + Phase A/B/C闭合
├── arm_controller.py           # 50Hz rt/arm_sdk 17关节锁腰控制 + 双Dex3-1控制 + 余弦限速插值 + 安全看门狗
├── mid360_lio.launch           # 轻量级 Mid-360 + FAST-LIO2 启动文件（无相机冲突）
├── start_lidar_odom.sh         # Mid-360 激光定位守护启停与 UDP 健康检查脚本
├── 0_generate_aruco.py         # 生成 300 DPI 1:1 物理尺寸 A4 ArUco 标定板 PNG/PDF
├── 1_test_vision.py            # 单测：纯视觉 3D 位置与面法线验证（零运动）
├── 2_teach_arm_poses.py        # 工具：阻尼态手掰录制双臂 + 双 Dex3-1 5组关键姿态
├── 3_test_arm_sequence.py      # 单测：原厂运控下原地 6 步独立夹取验收
├── 4_run_box_carry.py          # 初版：静态视觉进近搬箱流程
├── 5_follow_box.py             # 单测：相机 + 原始雷达融合全向动态跟踪（稳停 0.30 m）
├── 6_follow_and_carry.py       # 半自动联调：关键节点人工确认的完整搬箱闭环
├── 7_test_return_home.py       # 单测：独立测试抱箱走回原位精度与平衡性
├── 8_auto_box_carry.py         # 全自动主程序：零回车端到端搬箱闭环（支持 Ctrl+C 平滑退权急停）
├── assets/                     # 可直接 100% 比例打印的 ArUco 标定板 PNG/PDF
└── docs/
    ├── TECHNICAL_REVIEW.md     # 完整技术复盘（调试流程、18个实战坑、控制律与7层通信协议）
    └── MUJOCO_SIM_GUIDE.md     # GR00T-WBC / MuJoCo 离线仿真与迁移参考指南
```

---

## 快速上手（金字塔分步验收流程）

> ⚠️ **安全前提**：实机运行前请确保机器人处于原厂常规三自由度腰运控模式（遥控器 `L2+↑` 站立 → `R1+Y`，`FSM_ID = 501`），手持遥控器随时准备 `L2+B` 阻尼急停；并根据实际箱体与相机标定更新 `config.json`。

```bash
# 0. 生成并 100% 原尺寸打印 ArUco 标定板（贴于箱体正面中心）
python3 0_generate_aruco.py

# 1. 只读验证视觉识别（零动作）
python3 1_test_vision.py --duration 20

# 2. 阻尼模式下手掰示教 5 组双臂 + Dex3-1 姿态（写入 config.json）
python3 2_teach_arm_poses.py

# 3. 分模块单独验收
python3 5_follow_box.py                         # 相机+雷达融合动态全向跟踪
python3 3_test_arm_sequence.py --step-by-step   # 原地 6 步夹取与收臂
python3 7_test_return_home.py --with-carry-arms # 抱箱回原位定位与平衡

# 4. 半自动完整联调（关键节点需按 Enter 确认）
python3 6_follow_and_carry.py

# 5. 全自动端到端闭环（全程无需回车，支持 --release-wait / --place / --hold-at-end）
python3 8_auto_box_carry.py
```

---

## 依赖环境

- **硬件**：Unitree G1（29-DoF + 3-DoF 腰部，双 Dex3-1 灵巧手）、Jetson Orin NX、ZED 2i 双目相机、Livox Mid-360 激光雷达
- **软件**：Ubuntu 20.04 (ARM64)、Python 3.8+、`unitree_sdk2py`（需包含 `crc_aarch64.so`）、`opencv-contrib-python`、`numpy`；ROS 1 Noetic + `livox_ros_driver2` + FAST-LIO2（由 `start_lidar_odom.sh` 隔离拉起）
