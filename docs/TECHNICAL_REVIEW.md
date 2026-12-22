# Unitree G1 自主搬箱项目深度技术复盘报告

> **文档说明**：本文基于 Unitree G1 实机端到端搬箱闭环的全程实测数据与核心源码整理，记录调试演进、18 个高频工程排障、规控算法与通信协议细节。
> **硬件平台**：Unitree G1（29-DoF，3-DoF 主动腰部，`mode_machine=5`，固件 `sw 1.5.3`）+ NVIDIA Jetson Orin NX（8 核 ARMv8，15 GiB RAM，Ubuntu 20.04.6 / JetPack 5.1.1 / CUDA 11.4）+ ZED 2i 双目相机+ Livox Mid-360 3D 激光雷达（`192.168.123.120`）+ 双 Dex3-1 7-DoF 灵巧手。  
> **最终形态**：纯机载 Orin 独立运行（**零训练、无需外部 PC、无需 Docker**），在**原厂运控模式（`FSM_ID = 501`，遥控器 `R1+Y`）**下实现 [8_auto_box_carry.py](../8_auto_box_carry.py) 全自动端到端搬箱闭环。

---

## 一、项目全景与两天完整调试流程复盘

### 1.1 软硬件平台基线与最终实测指标

| 维度 | 实机配置 / 实测最终指标 |
| :--- | :--- |
| **机载计算与双 ROS 环境** | Jetson Orin NX（`1.9T NVMe`，剩余 `1.7T`）；同一系统共存 ROS 2 Foxy（CycloneDDS）与 ROS 1 Noetic（`~/G1NVA/G1Nav2D`、`~/g1_moto_nav_ws`），通过按需 `source` 隔离避免库冲突 |
| **网络拓扑** | `eth0` 内网：Orin `192.168.123.164` ↔ G1 主控板 `192.168.123.161` ↔ Mid-360 `192.168.123.120`；远程开发：Tailscale VPN `<ROBOT_VPN_IP>` |
| **目标物与作业场景** | 牛皮纸箱 `26.7 cm(长) × 22.5 cm(宽) × 9.5 cm(高)`（竖放时高出桌面约 `21 cm`），桌面高 `75.5 cm`；前立面粘贴 `9.0 cm` 贴纸（黑框 `70 mm`，`DICT_4X4_50 ID=0`） |
| **近距融合停稳精度** | `[FOLLOW-CAM]` 无缝切 `[FOLLOW-LIDAR-CLOUD]`（原始点云 `100~122 点/帧`，无 10 s 超时），实测稳停 **`X = 0.27~0.29 m`（胸距约 20 cm）、`Y ≈ 0.00 m`、箱面正对 `face = +3.7°~5.3°`** |
| **夹取与抱箱平衡指标** | 6 步宽距慢速夹取全程腰部 `Waist(R, P)` 稳在 **`±0.1°`**；62 s 抱箱行走+转弯全程 **`IMU roll <= ±2.4°`**，`WaistPitch` 稳在 `-0.028 ~ -0.005 rad`，零塌腰、零进阻尼 |
| **抱箱回原位闭环精度** | 直线后退 `0.35 m` → 掉头正走 → Phase C 斜向闭合（Mid-360 FAST-LIO2），实测终点误差 **`4.1 ~ 5.0 cm`**、航向误差 **`2.8° ~ 3.7°`** |

### 1.2 两天完整调试演进图

```mermaid
flowchart TD
    P1["Phase 1: 机载盘点与传感器实测 (12/21 14:08-16:58)\n双ROS排查 / Mid-360在线验证 / ZED 2i 2K双目测距(22.49cm) / 初版代码搭架"]
    P2["Phase 2: 跨网运维与视觉加固 (12/21 15:48-20:08)\nTailscale dpkg绕过冲突 + SSH免密 / Stereo-Box无码3D / 六联ArUco / IPPE镜像消歧"]
    P3["Phase 3: 运控架构选型与示教 (12/21 21:32 - 12/22 13:48)\n调试vs原厂模式对比 / 选定纯机载FSM 501 / 补crc_aarch64.so / 5组双臂+Dex3示教与单测通过"]
    P4["Phase 4: 视觉进近到全向动态跟踪 (12/22 13:48-16:18)\n修复顶面158度翻转与迈步死区 / 5_follow_box全向跟踪至0.30m通过 / 整合6_follow_and_carry"]
    P5["Phase 5: 攻克抬臂腿软与RPC丢包 (12/22 17:07-19:12)\n定位FSM 501漏锁WaistRoll/Pitch -> 补17关节锁腰 / 定位2100Hz回调抢GIL -> 改rt/lf/lowstate+按需Read"]
    P6["Phase 6: 抱箱行走稳态与Mid-360定位 (12/22 19:25-20:36)\nWaist kp=220+pitch_comp=-0.035消除晃动 / 宽距6步慢夹 / 接入Mid-360 FAST-LIO2 UDP桥 / backup_straight"]
    P7["Phase 7: 相机+原始Mid-360近距融合 (12/22 21:03-22:10)\n定位/body_cloud 0.58m盲区抓桌面 -> 改订原始/livox/lidar提取箱顶前沿 / 近距vy-vyaw解耦 / 8_auto_box_carry全自动跑通"]
    P8["Phase 8: Phase C防自绊修复与WBC规划 (12/22 22:22-12/23 00:03)\nCSV实锤纯横移7次自绊 -> 等比例斜向矢量+错步保护 / 盘点Orin本地WBC(wbc_fsm_g1/rl_sar) / 归档复盘"]

    P1 --> P2 --> P3 --> P4 --> P5 --> P6 --> P7 --> P8
```

### 1.3 分阶段逐时调试流水账（完整复盘）

| 阶段 | 时间 | 来源对话 | 调试动作与测试结果 | 关键产出 / 决策转折 |
| :--- | :--- | :--- | :--- | :--- |
| **1. 机载审计与视觉测距** | 12/21 14:08–16:58 | 相机 | 摸清 Orin 双 ROS 架构与 `~/wbc_fsm_g1`、`~/rl_sar`、`~/G1NVA` 等存量资产；确认 Mid-360（`.120`）与 ZED 2i（`/dev/video0`，`<ZED2I_SN>`）在线；利用机载 `SN<SERIAL>.conf` 与 `sensor_calibration.json` 2K 双目零改参实测箱宽 `22.49 cm`（真值 `22.5 cm`）、箱高 `9.55 cm`（真值 `9.5 cm`） | 搭建初版 `g1_box_carry`（`0~4` 脚本 + `vision/loco/arm`），算出 ZED 2i 在 `X<0.42~0.47 m` 存在近距下沿盲区 |
| **2. Tailscale 与免密 SSH** | 12/21 15:48–17:36 | WBC搬箱子 | 绕过出厂镜像 `chrony`/`systemd-timesyncd` APT 冲突安装 Tailscale `1.106.6`；解决机器人重启致 NodeKey 变更和 Mac 代理 `utun4` 劫持；配置 Ed25519 免密与 `Host unitree` | 建立稳定的跨局域网 10–14 ms 低延迟开发调试链路 |
| **3. 双目无码检测与 ArUco 加固** | 12/21 19:06–20:08 | WBC搬箱子 | 修复 ZED 2i USB 3.0 瞬断重连；构建 `StereoSGBM_3WAY` 无码 3D 纸箱检测（54/54 帧稳定，环形桌面剔除）；生成 6 联 9.0 cm A4 标定板 PNG/PDF；贴标实测发现 IPPE 镜像翻转导致 `13 cm` 跳变并彻底消歧（80/80 帧 `reproj=0.06~0.25 px`） | 视觉感知层成型，支持 `auto / aruco / stereo_box` 双后端 |
| **4. 架构选型与双臂/灵巧手示教** | 12/21 21:32 – 12/22 13:48 | WBC搬箱子 | 核对调试模式 `L2+R2`（`LocoClient` 返回 `3102`）与原厂高阶模式 `R1+Y`（`FSM 501`）差异及官方遥控表；评估 `g1-mocap-free-box-locomanipulation` 与 `GR00T-WBC` 后选定**纯机载原厂模式快速闭环**；补齐 `crc_aarch64.so`；增加 Dex3-1 示教与独立控指时序；查明左手 `middle_1` 历史编码器异常；完成 5 姿态对称示教，`3_test_arm_sequence.py` 实机一次通过 | 零训练完成双臂 15 关节 + 双 Dex3-1 14 关节精准夹箱动作 |
| **5. 静态进近 → 全向动态跟踪** | 12/22 13:48–16:18 | WBC搬箱子 | 预检发现死区比较 Bug 与顶面贴码 `yaw=+158.4°` 绕背 Bug；排查 `4_run_box_carry` 在 `0.48 m` 停步超时（迈步死区过低+容差过严）；按需求新写 [5_follow_box.py](../5_follow_box.py) 实现 `±45°` 全向跟踪并稳停 `0.30 m`（实测 `1.2 m → 0.30 m` 极稳）；整合出 [6_follow_and_carry.py](../6_follow_and_carry.py) | 攻克全向动态跟踪，确立施密特滞回与 `SetVelocity` 短租期范式 |
| **6. 攻克“抬臂腿软”与 RPC 丢包** | 12/22 17:07–19:12 | WBC搬箱子 | 首次联调一抬臂就腿软进阻尼 → 对比 `xr_teleoperate` 实锤 `rt/arm_sdk` 漏锁 `WaistRoll(13)/Pitch(14)` 导致发 `kp=0`；补齐 17 关节锁腰+限速+`FSM_MODE==0` 稳态检查，新写 [7_test_return_home.py](../7_test_return_home.py)；随后遇到 `FSM_ID=None` 报错 → 压测揪出 `500Hz+2×800Hz` 回调抢占 GIL 导致 RPC `3104`（40% 丢包）→ 改订 `20Hz rt/lf/lowstate` + Dex3 按需 `Read()`，压测 10/10 零丢包；`3_test_arm_sequence.py` 复测通过 | 解决原厂 `FSM 501` 下并发控制最致命的两个底层隐坑 |
| **7. 解决抱箱晃动、回位精度与卡死** | 12/22 19:25–20:36 | WBC搬箱子 | `7_test_return_home --with-carry-arms` 实测左摇右晃+朝向偏 → 数据实锤 `kp=80` 塌腰 `6.2°` + 两次 180° 猛转 → 升级 `waist_rp_kp=220, kd=4.0, pitch_comp=-0.035 rad`、`IMU roll <= ±2.4°` 彻底稳住；新增宽距 6 步慢夹（`0.35 rad/s`）解决推箱子；新增 Phase C 解决转身弧线甩偏 `56 cm`；引入 **Mid-360 FAST-LIO2 + UDP 桥** 解决腿部里程计滑移漂移并按要求保持**掉头正走**；修复阶段 4a `vy=0.10` 纯横移死区卡死为纯纵向 `backup_straight()` | 独立夹取、独立回位与激光厘米级定位全部达标 |
| **8. 相机+原始雷达融合 → 全自动闭环 → 防自绊** | 12/22 21:03 – 12/23 00:03 | WBC搬箱子 | 低位箱近距掉出 ZED 2i 下沿 → 接入 Mid-360 融合（支持换电自动拉起）；实测发现 `/body_cloud` 自带 `0.58 m` 盲区导致抓桌面不停前进 → 改订原始 `/livox/lidar`（`min_r=0.10 m`）动态扣桌面提取箱顶前沿（`82~122 点/帧`）+ 近距 `vy/vyaw` 解耦 + 箱面法线正对；`6_follow_and_carry.py` 全流程大获成功（终点误差 `4.1 cm / 2.8°`）；封装零回车全自动 [8_auto_box_carry.py](../8_auto_box_carry.py) 实机跑通；用 CSV 实锤终段右脚 7 次自绊源于纯横移 `vx=0` 并加入斜向矢量+错步保护；盘点 Orin 本地 WBC 资产并归档 [REVIEW_NOTES.md](../REVIEW_NOTES.md) | 达成全自动搬箱闭环，明确向调试模式本地 WBC 迁移路线 |

---

## 二、完整踩坑清单与根因/修复复盘（共 18 个实战坑）

> [!IMPORTANT]
> 标有 **★** 的为直接导致跌倒、撞桌、通信瘫痪或步态失稳的**高危核心深坑**，后续在调试模式或新机器人上开发时必须优先规避。

### A. 系统环境、依赖与远程运维（3 个坑）

| # | 踩坑现象 | 根因分析 | 排查手段与最终修复 | 相关位置 |
| :-: | :--- | :--- | :--- | :--- |
| 1 | `apt-get install tailscale` 报依赖未满足冲突 | 宇树出厂镜像同时装了 `chrony` 和 `systemd-timesyncd`（互斥 `Provides: time-daemon`），直接跑 `apt --fix-broken` 会破坏出厂授时配置 | 确认 `iptables/iproute2` 已就绪后，改用 `apt-get download tailscale tailscale-archive-keyring && sudo dpkg -i ...` 绕过 APT 全局检查，零破坏安装 `1.106.6` | WBC搬箱子 |
| 2 | Tailscale 授权后 Mac `ping <ROBOT_VPN_IP>` 报 `unknown peer` / 走代理 TUN | 认证中途机器人 17:02 重启导致本地 `tailscaled` NodeKey 重置回 `NeedsLogin`；Mac 侧代理软件 `utun4 (198.18.0.1)` 截获未知流量 | 机载端重跑 `sudo tailscale up --hostname=unitree --operator=unitree` 重新授权；核实路由走 `utun6 (100.64.0.0/10)`，IPv6 直连 10–14 ms | WBC搬箱子 |
| 3 | `3_test_arm_sequence.py` 崩溃报找不到 `crc_aarch64.so`；双 ROS 混 `source` 致 `ros2 bag` 符号报错 | `unitree_sdk2py-1.0.1-py3.8.egg` 打包遗漏 `utils/lib/crc_aarch64.so`；`~/.bashrc` 同时 source Noetic 会让 `libclass_loader.so` 污染 Foxy | 从源码目录 `~/unitree_sdk2_python/.../utils/lib/` 拷入 `crc_*.so` 到 egg；保持 `~/.bashrc` 交互选择 ROS，本项目中 ROS1 仅在子 shell 内加载并通过 UDP 隔离 | [start_lidar_odom.sh](../start_lidar_odom.sh#L64-L68) |

### B. 相机、视觉检测与几何标定（5 个坑）

| # | 踩坑现象 | 根因分析 | 排查手段与最终修复 | 相关位置 |
| :-: | :--- | :--- | :--- | :--- |
| 4 | ZED 2i 首次打开偶发 `V4L2: can't open camera`；设备名带 `OV0001` | `dmesg` 显示 USB 3.0 总线 `2-2.1` 瞬断重枚举（`dev 3→4→5`）；`OV0001` 是 ZED UVC 通用占位符而非真实 SN（真实标定文件为 `SN<SERIAL>.conf`） | `vision.py:open()` 增加 3 轮多路径重试（`by-id` + `/dev/video0..1`）并丢弃预热帧；显式固定读取 `<ZED2I_SN>` 出厂双目与雷相外参 | [vision.py](../vision.py#L218-L256) |
| 5 | 无码 `stereo_box` 检测木桌上的纸箱时宽度膨胀（`21.7→36.4 cm`），贴白标后 Y 中心偏移 | 浅色木桌与牛皮纸箱 HSV/LAB 色彩重叠；白色 ArUco 贴纸在纸箱掩码中间“打洞” | 引入**局部环形支撑面剔除**（取候选区域外环高度中位数 `z_support`，仅保留 `z >= z_support + 0.020 m`）+ 掩码凸包填充，实测 54/54 帧稳定，贴标后 Y 偏差压到 `2 mm` | [vision.py](../vision.py#L460-L600) |
| 6 | ArUco 在 `1.37 m` 处频繁出现 `13 cm` 横向 `dY` 跳变、航向正负翻转 | 单目平面 `SOLVEPNP_IPPE_SQUARE` 在小像素（~24 px）下存在固有**双解镜像翻转歧义**（真解垂直 `|nz|=0.046`，幽灵解倾斜 `|nz|=0.781`） | 改用 `cv2.solvePnPGeneric(..., SOLVEPNP_IPPE_SQUARE)`，以物理先验最小化 `min(|nz|, |1-|nz||)` 筛选垂直/水平真解 + 下半带 2× 上采样 ROI 抗频闪，实测 80/80 帧零翻转 | [vision.py](../vision.py#L306-L339) |
| 7 | 干跑检测 `yaw = +158.4°, dX = +1.177 m`，停靠点算到了箱子背面 | 贴纸平贴在箱顶面时法线朝 `+Z`，直接投影 `normal_body[:2]` 只剩微小水平噪声，随机反向指向箱后 | `|normal_body.z| >= 0.65` 时自动识别为顶面贴码，改选贴纸 4 条面内水平轴中与视线点积最大者；并增加硬安全护栏 `dot(n_xy, los_xy) >= 0`；规范将贴纸贴于竖直前立面 | [vision.py](../vision.py#L357-L384) |
| 8 | 走到 `X < 0.43 m` 时 ZED 2i 彻底丢失前立面 ArUco 码 | 几何实算：ZED 2i 固连俯角 `17.66°` + 半垂直视场 `34.1°` = `51.8°` 最大下视角；桌面矮箱（`Z=-0.35 ~ -0.43 m`）在 `X <= 0.45 m` 时下边缘投影 `v > 720 px` 滑出画面 | 早期采用分段停距+盲推；最终通过 **ZED 2i + 原始 Livox Mid-360 点云 + FAST-LIO2 锚点三层融合**从根源打通近距盲区 | [lidar_pose_bridge.py](../lidar_pose_bridge.py#L173-L283) |

### C. 机械臂、Dex3-1 灵巧手与原厂 FSM 501 安全（5 个坑）

| # | 踩坑现象 | 根因分析 | 排查手段与最终修复 | 相关位置 |
| :-: | :--- | :--- | :--- | :--- |
| 9 | **★ 跟踪到箱前刚一抬臂，机器人腿部瞬间发软进入橙灯阻尼保护** | 29-DoF G1 在 `FSM 501`（三自由度腰）下，`rt/arm_sdk` 必须接管全部 **17 个上肢关节**；初版只写了 15 关节，漏掉 **`WaistRoll(13)` 和 `WaistPitch(14)`**，报文默认发 `kp=0, kd=0, mode=0`。抬臂重心前移瞬间塌腰触发下肢跌倒保护；同时抬臂过快（`1.0 rad/s`）且未等腿部停稳 | 对比 `g1_arm7_sdk_dds_example.py` 与 `xr_teleoperate` 后：1）补齐 17 关节（12~28）全发 `mode=1`、`mode_machine=5`；2）`WaistRoll/Pitch` 锁当前站立角；3）抬臂前强制轮询 `FSM_MODE == 0` 稳停 `1.0 s`；4）关节限速 + IMU/电机安全看门狗 | [arm_controller.py](../arm_controller.py#L37-L43), [L368-L393](../arm_controller.py#L368-L393) |
| 10 | **★ 明确处于 `FSM 501`，程序却频繁报 `FSM_ID=None` 安全拦截退出** | 实机压测发现 `LocoClient._Call(7001)` 返回 `3104`（超时，丢包率 ~40%）。根因是 `rt/lowstate`（500 Hz）+ 左右 `rt/dex3/*/state`（各 ~800 Hz）合计 **>2100 次/秒 C→Python 回调**疯狂抢占 Python GIL，饿死 DDS RPC 接收；加之在 50 Hz 环内调同步 RPC 及启动未等 DDS 发现 | 1）改订低频 **`rt/lf/lowstate`（20 Hz）**，`queueLen=1`；2）Dex3 状态**取消回调改为按需 `Read()`**；3）50 Hz 轨迹环内彻底移除同步 RPC，改被动读 `lowstate`；4）初始化留 `0.35 s` 发现窗 + 3 次重试。压测从 60% 跃升至 **10/10 零丢包** | [arm_controller.py](../arm_controller.py#L161-L175), [loco_odom.py](../loco_odom.py#L99-L105) |
| 11 | **★ 抬着手臂走路严重左摇右晃，且腰部明显前塌** | 实测日志：`waist_rp_kp=80` 时仅抬手 `WaistPitch` 就前塌 `+0.109 rad (6.2°)`（承受 ~8.8 N·m 悬臂重力矩），走完 `WaistRoll` 歪 `-4.4°`；叠加 `turn_and_walk` 15° 阈值无滞回急停急启 + `FINE` 阶段三轴满速混发 `(vx, vy, vyaw)` | 1）对齐 `xr_teleoperate` 将腰部刚度提高至 **`kp=220, kd=4.0`**，并加入抬臂期动态后仰补偿 **`waist_pitch_comp_rad = -0.035 rad`**（回 `home` 自动撤除）；2）`WaistYaw` `kp=150, kd=3.0`；3）导航加 `24°/10°` 滞回与降速解耦。实测全程 `IMU roll <= ±2.4°`、`WaistPitch` 零前塌 | [config.json](../config.json#L211-L220), [arm_controller.py](../arm_controller.py#L82-L85) |
| 12 | Dex3-1 手指未控制、手臂手指碰箱、抬臂直接扫推箱子；左手 `middle_1` 延迟 | `rt/arm_sdk` 不含灵巧手；旧示教 `pre_open` 肩横摆略内收（`L_ShRoll=-0.052`），从 `home` 直接抬起以 `0.55 rad/s` 会扫到箱子正面；机载历史日志确认左手 `[4] middle_1` 曾有编码器异常 | 1）完整接入 `rt/dex3/{left,right}/cmd`（`mode=j\|0x90`, 60°C 温控）；2）**强制手/臂解耦时序**：先闭手宽距抬臂 → 张指 → 对准；收回前先闭指再降臂；3）新增 `get_wide_lift_pose()`（`L_ShRoll>=+0.28, L_ShYaw>=+0.18`）绕开箱体 + 限速 `0.35 rad/s` | [arm_controller.py](../arm_controller.py#L616-L706) |
| 13 | 长时间调试电量掉至 `16% (44.23V / 单体 3.40V)` 逼近低电保护 | G1 站立+双臂持续输出功耗高，低电下动态载荷极易触发电池保护强制切阻尼 | `arm_controller` 实时订阅 `rt/lf/bmsstate`，启动时打印 SOC/整包电压并在 `<=20%` 给出显式告警 | [arm_controller.py](../arm_controller.py#L247-L254) |

### D. 相机 + Mid-360 激光雷达近距融合（3 个坑）

| # | 踩坑现象 | 根因分析 | 排查手段与最终修复 | 相关位置 |
| :-: | :--- | :--- | :--- | :--- |
| 14 | 换电重启后融合失效卡死 `[WAIT]`；远程 `pkill -f` 误杀自身 SSH 会话 | 重启后 ROS1 Mid-360 LIO 守护进程未运行；`pkill -f "lidar_pose_bridge.py"` 正则匹配到了包含该字符串的远端 bash 命令行本身 | 1）`loco_odom.py:init()` 自动探测 UDP `18765`，无数据时自动拉起 `start_lidar_odom.sh`；2）`start_lidar_odom.sh` 改用锚定模式 `pkill -f "^python3 .*lidar_pose_bridge\.py"` + `pkill -x` | [loco_odom.py](../loco_odom.py#L74-L97), [start_lidar_odom.sh](../start_lidar_odom.sh#L21-L25) |
| 15 | **★ 近距接管后机器人停不下来、追着桌子一直往前走且方向歪斜** | 实测点云解剖发现 3 个叠加机制：1）FAST-LIO2 `/body_cloud` 内置 **`~0.58 m` 球形盲区**，矮箱走近后点云直接消失；2）G1 下巴/胸口在正前方形成 **`-47°` 物理遮挡锥**；3）旧搜索框截掉了竖放纸箱的上半截（`Z=-0.25 m`），反而向下抓到了 `X=0.44 m, Z=-0.50 m` 的白色桌面点云，并用 EMA 把箱子世界坐标一路往前拖，质心偏到 `Y=+0.10 m` 又把机身拧歪 | 1）改订**原始 `/livox/lidar`（`CustomMsg`，盲区仅 `0.10 m`）**；2）每帧在箱底动态估计桌面高度 `z_table`，严格提取 **`z >= max(z_table+0.07m, z_cam-0.035m)` 至 `z_cam+0.19m`** 的箱体上沿/顶前沿点云（实测稳获 `82~122 点/帧`，抖动 `<±1.5 mm`）；3）前沿 `7 cm` 切片 + 宽物体过滤（`y_span > 0.30 m` 拒收）+ 单帧跳变门限 `<= 0.14 m` + 屏蔽肩臂自击点；4）俯角 `< -45.5°` 时自动切漂移极小的 `mid360_lio` 全局锚点 | [lidar_pose_bridge.py](../lidar_pose_bridge.py#L53-L66), [L153-L283](../lidar_pose_bridge.py#L153-L283) |
| 16 | **★ `0.30 m` 极近距左右来回震荡，且 10 秒后丢锁退回 `[WAIT]`** | 在 `X = 0.30 m` 时，`5 cm` 停步惯性即可折算出 `atan2(0.05, 0.30) ≈ 10°` 方位角，叠加 `vy=±0.13` 与 `vyaw=±0.37` 加双足迈步延迟形成极限环震荡；旧代码对所有雷达模式统一加了 `cam_age <= 10 s` 硬超时 | 1）近距区（`X <= 0.48 m`）**彻底解耦 `vy` 与 `vyaw`**（小偏仅横移、大偏仅转向）+ `0.6 s` 停步防反弹窗口 + 放宽唤醒阈值（`wake_tol_y=8.5 cm, wake_yaw=12°`）；2）原始点云持续命中（`mid360_cloud`）**取消 10 s 超时**，仅纯盲推 `mid360_lio` 保留 `8~10 s` 安全上限 | [5_follow_box.py](../5_follow_box.py#L195-L246), [6_follow_and_carry.py](../6_follow_and_carry.py#L260-L285) |

### E. 导航回原位与双足步态动力学（2 个坑）

| # | 踩坑现象 | 根因分析 | 排查手段与最终修复 | 相关位置 |
| :-: | :--- | :--- | :--- | :--- |
| 17 | 回原位实际偏离几十厘米；阶段 4a 卡死 50 s 报后退失败；180° 掉头把机器人甩偏 `56 cm` | 1）`rt/odommodestate` 为纯腿部运动学里程计，走 3 m 累计滑移漂移 30~80 cm；2）抱箱下 `vy = 0.10 m/s` 低于 G1 迈步死区，阶段 4a `walk_relative(pos_tol=4 cm)` 死抠横向偏差导致零位移超时；3）抱箱重心前移，原地 180° 自转走出大弧线把位置甩离 `56 cm` | 1）接入 **Mid-360 FAST-LIO2（带全局回环）** 厘米级定位；2）阶段 4a 独立为纯纵向 `backup_straight()`（绝不横移）；3）`min_vy` 提至 `0.15 m/s`；4）阶段 4b 保持**掉头正走** + 新增 **Phase C 转后二次位置闭合**，同时满足位置和航向才结束 | [loco_odom.py](../loco_odom.py#L319-L385), [L606-L766](../loco_odom.py#L606-L766) |
| 18 | **★ 终段回原位精调时右脚疑似被绊、向右猛弹 18 cm，重复 7 次才停稳** | 拉取 `/tmp/g1_return_log.csv` 逐帧核对：**7 次右弹 100% 发生在 `cmd=(0.00, +0.15, 0.00)` 纯左横移之后**！抱箱前伸+硬锁腰（`kp=220`）时，零前后步幅的纯横移导致右脚内收擦碰地面/支撑腿，`WaistRoll` 瞬间受力冲到 `+0.06 rad` 触发原厂救平衡向右大跨步；且 `t=60.2s` 其实已到 `5.8 cm`，因 `CLOSE-HOLD` 无滞回被 `3 cm` 停步头部晃动打断 | 1）Phase C 改**等比例斜向矢量收敛**（`ex_b/ey_b` 同时归零）；2）新增**防绊脚前后错步保护**：一旦需要横移且 `|vx|<0.08`，强制混入 `±0.08 m/s` 前后步幅并将 `|vy|` 压至 `0.13~0.14 m/s`，保持双脚前后间距；3）`CLOSE-HOLD` 增加 `+4.5 cm` 滞回（进 `<=9 cm`、退 `>13.5 cm`） | [loco_odom.py](../loco_odom.py#L680-L760), [config.json](../config.json#L191-L203) |

---

## 三、重要工程经验、关键技术点与核心技术点

### 3.1 重要的工程方法论（可复用到所有人形机器人项目）

1. **逐级验证的“金字塔调试范式”**：
   `只读传感器验证 (1_test_vision / 2K双目测距)` → `零动作干跑 (--dry-run)` → `单模块拆解验收 (5跟踪 / 3夹取 / 7回位)` → `关键节点人工确认联调 (6_follow_and_carry: Enter/r/q)` → `倒计时全自动闭环 (8_auto_box_carry)`。每级把单点变量剥离干净，再做串联。
2. **用数据波形说话，拒绝“体感盲调”**：
   引入 `/tmp/g1_return_log.csv`（17 维遥测：时间、阶段、位姿、误差、IMU R/P、腰部 R/P、三轴指令、RPC 返回码）和实景调试抓图（`/tmp/g1_now_left.jpg` 等），直接凭数据实锤了“塌腰 6.2°”、“转身甩偏 56 cm”、“`/body_cloud` 0.58 m 盲区”和“7/7 纯横移自绊”。
3. **安全永远前置**：
   - 程序级：配置 `poses_calibrated` 门禁、启动查 `FSM_ID`、抬臂查 `FSM_MODE == 0` 稳态、`SIGINT/SIGTERM` 捕获立即停车 + 余弦平滑降权释放（绝不硬断电摔臂）。
   - 硬件级：随时遥控 `L2+B` 阻尼急停 + 电量监控（`BMS <= 20%` 预警）+ 灵巧手 `60°C` 自动卸力。
4. **物理几何先算后测**：
   对 ZED 2i 垂直视场角（`51.8°`）和 Mid-360 下巴遮挡锥（`-47°`）提前做精确三角投影计算，比盲目试错节省数小时。

### 3.2 关键技术点（系统工程稳定性支柱）

1. **双 ROS / 零依赖进程隔离桥（UDP JSON）**：ROS 1 Noetic（`/opt/ros/noetic`）与 `unitree_sdk2py` / OpenCV 控制脚本完全解耦，仅通过 `127.0.0.1:18765`（20 Hz 位姿+箱子）与 `18766`（相机 Hint）通信，避免 Python 路径、OpenCV、DDS/ROS 动态库冲突。
2. **Python 并发 GIL 治理**：实测揭示 `unitree_sdk2py` 订阅回调是 C 线程高频回调 Python，一旦叠加 `500 Hz + 2×800 Hz` 会导致 `LocoClient` RPC 40% 超时。采用**低频状态话题（`rt/lf/lowstate` 20 Hz）+ 高频传感器按需 `Read()` + `queueLen=1` + 实时环内零同步 RPC**，彻底消除丢包。
3. **双目+ArUco 鲁棒感知与 1:1 物理尺度打印**：`0_generate_aruco.py` 写入 PNG `pHYs` 300 DPI 元数据及精确毫米 PDF 包装；`vision.py` 实现 IPPE 物理法线消歧、顶面/立面自适应、2× 局部上采样抗频闪及无码 StereoSGBM 兜底。
4. **双阈值施密特触发滞回 + 迈步死区补偿**：人形机器人在双足步态下天然存在**最小迈步死区**（空手 `vx>=0.12, vy>=0.10, vyaw>=0.18`；抱箱 `vx>=0.13, vy>=0.15, vyaw>=0.18`）与**停步惯性晃动（3–5 cm）**，必须用“进窄退宽”双阈值与死区抬升配合，才能做到“既推得动、又停得死”。
5. **零训练手工示教与手/臂碰撞时序解耦**：无需逆运动学/轨迹规划库，在 `L2+B` 阻尼模式手掰录 5 组对称关键帧；自动构造 `wide_lift` 宽距避障过渡点，严格分离手指开合与双臂升降。

### 3.3 核心技术点（五大硬核技术突破）

1. **原厂 `FSM 501` 下 17 关节全腰锁刚度与动态俯仰补偿**：
   突破 `rt/arm_sdk` 在 29-DoF 三自由度腰固件上的典型“塌腰掉阻尼”难题——同步驱动关节 `12..28`（含 `WaistRoll 13 / WaistPitch 14`），采用 `kp=220, kd=4.0` 抗衡双臂 + Dex3-1 + 纸箱的 ~9 N·m 悬臂力矩，并在抬臂后叠合 `-0.035 rad` 腰部微后仰补偿抵消质心前移，使 `IMU roll <= ±2.4°` 且完全保留原厂下肢平衡与行走能力。
2. **ZED 2i 视觉 + 原始 Mid-360 点云 + FAST-LIO2 三层互补融合**：
   - 远距（`>0.45 m`）：ZED 2i ArUco 语义识别目标身份、3D 位置与箱面法线，在无漂移 `map` 系持续滤波锚定，同时在线标定 `dx_bias = EMA(cam_x - raw_lidar_x)`。
   - 近距（`0.22~0.45 m`）：绕过 `/body_cloud` 的 `0.58 m` 盲区，直接订阅原始 `/livox/lidar`（`CustomMsg`，盲区 `0.10 m`），实时估计下方桌面平面 `z_table`，严格提取桌面上方 `>= 7 cm` 直到箱顶前沿的 7 cm 切片点云（`82~122 pts/frame`），持续闭环无超时。
   - 极端遮挡兜底（俯角 `< -45.5°`）：无缝切 `mid360_lio` 全局锚点，配合**重力水平投影**消除走路俯仰抖动。
3. **近距箱面法线正对与 `vy / vyaw` 解耦控稳**：
   在 `X <= 0.72 m` 利用 `map` 系圆形 EMA 滤波后的箱面法线计算虚拟对正横偏 $e_y = y - d_{\text{target}} \sin(\Delta\psi_{\text{face}})$，斜向接近也能自动把胸口摆正平行于桌沿；在 `X <= 0.48 m` 强制解耦横移与转向并加 `0.6 s` 防反弹窗，彻底终结近距极限环震荡。
4. **抱箱回原位三阶段抗滑移+防自绊规控**：
   以 Mid-360 FAST-LIO2（带全局回环）替代腿部里程计消除 30~80 cm 滑移漂移；用 `backup_straight` 替代含横移的回退；在 `turn_and_walk` 原地掉头后新增 **Phase C 二次位置闭合**，通过**等比例斜向矢量收敛 + 防自绊前后错步保护（禁止 `vx=0` 纯横移，强制混入 `±0.08 m/s` 纵向步幅）**根治抱箱右脚内收自绊。
5. **面向未来本地 WBC 的松耦合分层架构**：
   感知（ZED 2i + Mid-360）、全局定位（FAST-LIO2 UDP）、灵巧手（Dex3-1）、双臂姿态与上层任务状态机占整套系统 **80%+ 工作量**且与底层运控解耦，切换到调试模式本地 WBC 时只需替换底层执行适配层。

---

## 四、机器人是如何被控制运动的？（底层机理与双模式对比）

### 4.1 当前方案：原厂高阶运控混合架构（`FSM 501`）

在本项目中，我们**没有**进入低层调试模式（`L2+R2`），而是让机器人保持在**原厂三自由度腰常规运控模式（遥控器 `L2+↑` 锁定站立 → `R1+Y`，`FSM_ID = 501`）**。整个机器人的 **43 个电机（29 个躯干/腿/臂关节 + 14 个双 Dex3-1 手指关节）** 按三条独立但协同的通道被驱动：

```mermaid
flowchart TB
    subgraph ORIN["机载 Jetson Orin (192.168.123.164)"]
        FSM["上层任务状态机\n6_follow_and_carry / 8_auto_box_carry"]
        LOCO["G1LocoOdom\nloco_odom.py"]
        ARM["G1ArmController (50Hz 后台线程)\narm_controller.py"]
    end

    subgraph MB["G1 运动控制主控板 (192.168.123.161)"]
        SPORT["原厂 sport 运控服务 (FSM 501)\n高频全身平衡 + 步态规划器"]
        BLEND["固件权重混合器\nu = (1-w)*u_factory + w*u_arm_sdk"]
    end

    subgraph ACT["机器人 43 个执行器"]
        LEGS["下肢 12 关节 (0..11)\n左腿 0..5 / 右腿 6..11"]
        UPPER["上肢 17 关节 (12..28)\n三轴腰 12..14 + 左臂 15..21 + 右臂 22..28"]
        HANDS["双 Dex3-1 灵巧手 14 关节\n左手 0..6 / 右手 0..6"]
    end

    FSM -->|"期望速度 (vx, vy, vyaw)"| LOCO
    FSM -->|"目标轨迹 / 夹紧刚度 / 手指位姿"| ARM

    LOCO -->|"DDS RPC: sport API 7105\nSetVelocity(vx, vy, vyaw, dur)"| SPORT
    ARM -->|"DDS Pub @ 50Hz: rt/arm_sdk\nLowCmd_ (17关节 q/kp/kd + w=cmd[29].q + CRC32)"| BLEND
    ARM -->|"DDS Pub @ 50Hz:\nrt/dex3/{left,right}/cmd (HandCmd_, mode=j|0x90)"| HANDS

    SPORT -->|"500Hz+ 闭环力矩/PD"| LEGS
    SPORT -->|"u_factory (默认摆臂与腰态)"| BLEND
    BLEND -->|"融合后 PD 目标"| UPPER
```

1. **下肢迈步与动态平衡（关节 `0..11`）**：
   - 完全由 G1 主控板固件内的 `sport` 运控策略负责（闭环吸收重心偏移、维持双足平衡、生成步态落脚点）。
   - Orin 侧 [loco_odom.py](../loco_odom.py#L300-L317) 通过 `LocoClient.SetVelocity(vx, vy, vyaw, duration)`（API `7105`）下发**短租期速度指令**（`duration = 0.22 ~ 0.35 s`）。一旦控制脚本崩溃或断连，超过 `duration` 机器人自动安全刹停（相比官方 `Move(..., continous_move=True)` 租期高达 `864000 s` 要安全得多）。
2. **双臂与三自由度腰覆盖控制（关节 `12..28`）**：
   - Orin 侧 [arm_controller.py](../arm_controller.py#L353-L397) 启动 `RecurrentThread` 以 **50 Hz（`dt = 0.02 s`）** 持续向 `rt/arm_sdk` 发布 `unitree_hg::LowCmd_`。
   - **报文头与校验**：设置 `mode_pr = 0`、`mode_machine = 5`（与 `rt/lf/lowstate` 一致），每帧调用 C 库 `crc_aarch64.so` 计算 `CRC32` 写入 `low_cmd.crc`。
   - **平滑权重接管**：复用第 29 号未用槽位 `motor_cmd[29].q` 作为混控权重 $w \in [0, 1]$。固件内部按如下方式融合：
     $$u_{\text{upper}} = (1 - w)\,u_{\text{factory}} + w\,u_{\text{arm\_sdk}}$$
     启动时在 `1.2 s` 内按余弦曲线从 $0 \to 1$ 接管（同时目标角初始化为当前实测关节角，实现**零冲击无缝切换**）；退出时在 `1.5 s` 内从 $1 \to 0$ 退权并补发 15 帧零权重包。
   - **17 关节 PD 控制律**：对每个受控关节 $j \in \{12..28\}$ 下发 `mode = 1, dq = 0, tau = 0` 与目标位置/刚度 $(q_j^*, K_{p,j}, K_{d,j})$，电机底层执行阻抗 PD：
     $$\tau_j = K_{p,j}(q_j^* - q_j) - K_{d,j}\dot{q}_j$$
     - **肩/肘/腕（`15..28`）**：常规运动用 `default_kp`（肩 `50/50/45`、肘 `45`、腕 `25`，`kd=1.5/1.0`）；夹箱阶段（`clamp / lift_carry`）平滑插值切到柔和刚度 `clamp_kp`（肩 `40/32/32`、肘 `35`、腕 `20`），提供柔顺夹持力避免压坏纸箱或过流。
     - **三轴腰（`12, 13, 14`）**：`WaistYaw(12)` 锁死在站立初角（`kp=150, kd=3.0`）；`WaistRoll(13)` 与 `WaistPitch(14)` 锁死在站立初角（`kp=220, kd=4.0`），抬臂期间对 `WaistPitch(14)` 平滑叠加 `-0.035 rad` 后仰补偿。
3. **双 Dex3-1 灵巧手独立控制（左右各 7 关节）**：
   - Dex3-1 挂载在独立 DDS 话题 `rt/dex3/left/cmd` 与 `rt/dex3/right/cmd`（`unitree_hg::HandCmd_`），不走 `rt/arm_sdk` 也不需要 `crc_aarch64.so`。
   - 每个电机控制字按官方 RIS 协议打包为 **`mode = j | 0x90`**（低 4 位为关节 ID `0..6`，`0x10` 为位置控制使能位，`0x80` 为固件超时防失控位），配合 `kp = 1.0, kd = 0.1`、左右镜像硬限位（`DEX3_LIMITS`）与每 `0.5 s` 一次的 `60°C` 温度守护（超温自动置 `kp=kd=0` 卸力）。

### 4.2 原厂运控模式（`FSM 501`）vs 调试模式本地 WBC（`L2+R2`）核心差异

| 对比维度 | 原厂运控模式（当前已跑通，`R1+Y` / `FSM 501`） | 调试模式本地 WBC（下一阶段，`L2+R2` 黄灯） |
| :--- | :--- | :--- |
| **原厂 `sport` 服务状态** | 运行中（`GetFsmId() == 501`） | **已暂停**（`LocoClient` RPC 返回 `3102`，`rt/arm_sdk` 失效） |
| **全身 29 关节控制入口** | 下肢走 `LocoClient.SetVelocity` RPC + 上肢走 `rt/arm_sdk` | Orin 本地 WBC 进程**唯一发布 `rt/lowcmd`**（一次性控制全部 `0..28` 关节） |
| **平衡保障来源** | 宇树主控板内置高阶平衡器 | Orin 本地运行 RL/ONNX 全身策略（如 `~/wbc_fsm_g1` 或 HOMIE / GR00T-WBC） |
| **抱箱优势与局限** | 零训练即开即用，当前已跑通轻/中载桌面搬箱；但原厂走路策略并非为胸前重载设计，对纯横移敏感 | 若采用上下肢解耦的操作型 WBC（如 HOMIE / GR00T-WBC），可支持任意手臂姿态、重载与下蹲高度控制 |
| **`g1_box_carry` 复用度** | 100% 原生运行 | **80%+ 直接复用**（ZED 2i + 原始 Mid-360 融合、FAST-LIO2 定位、Dex3-1、5 组示教姿态、上层状态机全部不动，只需在 WBC 中接管速度指令和 `rt/arm_sdk` 上肢目标） |

---

## 五、完整控制流程与规控流程（Planning & Control Pipeline）

### 5.1 五阶段端到端任务状态机

以全自动主入口 [8_auto_box_carry.py](../8_auto_box_carry.py)（底层复用 [6_follow_and_carry.py](../6_follow_and_carry.py)、[loco_odom.py](../loco_odom.py)、[arm_controller.py](../arm_controller.py)）为例，完整规控状态流如下：

```mermaid
stateDiagram-v2
    [*] --> Stage1_Init : 启动程序 (FSM 501)
    Stage1_Init : 阶段1 起点锚定与自检\n自动拉起Mid-360 LIO\n记录(x0,y0,yaw0) / 检FSM与BMS

    Stage1_Init --> Stage2_Track : 自检通过
    state Stage2_Track {
        [*] --> Far_CAM
        Far_CAM : 远/中距 CAM主控 (X > 0.45m)\nArUco全向跟踪 + 向桥发Hint锚定与标定dx_bias
        Far_CAM --> Near_Fused : X <= 0.45m 丢码
        Near_Fused : 近距融合 (LIDAR-CLOUD 无超时 / LIDAR-LIO 8s)\n原始/livox/lidar提取箱顶前沿\n近距vy/vyaw解耦 + 箱面法线正对
        Near_Fused --> Far_CAM : 重新见到ArUco
        Near_Fused --> Locked : 施密特滞回稳停 1.2s\n(|dX|<=3.5cm, |dY|<=3.8cm, |yaw|<=5.5deg)
        Far_CAM --> Locked : 高位手持直接稳停 1.2s
        Locked --> [*]
    }

    Stage2_Track --> Settle_Check : 停车并等 FSM_MODE==0 满 1.0s
    Settle_Check --> Stage3_Grasp : 倒计时1.5s(自动) 或 Enter(半自动)

    state Stage3_Grasp {
        [*] --> EnableSDK : arm.enable (w 0->1, 锁17关节腰臂)
        EnableSDK --> WideLift : 1/6 宽距慢抬臂(闭手, ShRoll>=0.28, <=0.35rad/s)
        WideLift --> OpenHand : 2/6 张开Dex3-1手指
        OpenHand --> PreOpen : 3/6 从外侧对准 pre_open
        PreOpen --> Reach : 4/6 前伸箱侧 reach
        Reach --> Clamp : 5/6 切clamp_kp柔和夹紧
        Clamp --> Lift : 6/6 慢速抬起 lift_carry (+pitch_comp)
        Lift --> [*]
    }

    Stage3_Grasp --> Stage4a_Backup : 抱起后静态安全复核 (1.0s)
    Stage4a_Backup : 阶段4a 纯纵向直线后退\nbackup_straight(0.35m, 禁横移)

    Stage4a_Backup --> Stage4b_Return : 离开桌面
    state Stage4b_Return {
        [*] --> PhaseA : Phase A: 掉头正走 (24/10deg滞回)\n走至 dist <= 0.22m
        PhaseA --> PhaseB : 停稳0.5s
        PhaseB : Phase B: 原地对准原朝向 yaw0\n(<25deg降速0.18rad/s, 稳停0.5s)
        PhaseB --> PhaseC : dist > 9cm (转身弧线甩偏)
        PhaseB --> NavDone : dist<=9cm 且 |eyaw|<=6.5deg
        PhaseC : Phase C: 保持朝向斜向矢量闭合\n防自绊错步保护(混vx>=0.08)\nCLOSE-HOLD滞回(9cm/13.5cm)
        PhaseC --> PhaseB : 若yaw漂移再复核(最多2轮)
        PhaseC --> NavDone : dist<=12cm 且 |eyaw|<=7deg
        NavDone --> [*]
    }

    Stage4b_Return --> Stage5_Release : 回到原位
    state Stage5_Release {
        [*] --> Countdown : 5s倒计时提醒接箱 (或--place落桌)
        Countdown --> WideOpen : 1/3 宽距张臂离开箱子
        WideOpen --> CloseHand : 2/3 先闭合Dex3-1手指回home
        CloseHand --> LowerHome : 3/3 慢速降臂回home (撤pitch_comp)
        LowerHome --> ReleaseSDK : 1.5s余弦降权 w:1->0 + 15帧零包
        ReleaseSDK --> [*]
    }

    Stage5_Release --> [*] : 任务完成
```

### 5.2 各阶段规控核心算法与控制律详解

#### 1）阶段 2：全向动态跟踪与近距箱面正对（[6_follow_and_carry.py](../6_follow_and_carry.py#L72-L310)）
- **输入坐标滤波**：指数移动平均 $x_k = \alpha x_{\text{raw}} + (1-\alpha)x_{k-1}$（视觉/点云 $\alpha=0.45$，纯 LIO 锚点 $\alpha=0.60$）。
- **箱面法线对正虚拟横偏（`X <= 0.72 m` 且 `face_yaw_valid`）**：
  当桥接节点累积了 $\ge 3$ 帧高质量垂直面观测（`0.30 <= bx <= 1.05 m`，`reproj <= 2.0 px`，`|normal_z| <= 0.38`，`edge_margin >= 10 px`）时，用 `map` 系中滤波后的箱面法线与当前机器人朝向作差得到 $\Delta\psi_{\text{face}}$，修正横向目标使机器人停在箱面法线上：
  $$e_x = x - d_{\text{target}}, \qquad e_y = y - d_{\text{target}} \sin(\Delta\psi_{\text{face}}), \qquad e_{\psi} = \Delta\psi_{\text{face}}$$
  远距或未激活面正对时则退化为方位角跟踪：$e_y = y$，$e_{\psi} = \beta = \text{atan2}(y, \max(x, 0.10))$。
- **双阈值施密特触发停稳 + `0.6 s` 防反弹窗口**：
  - 进入停稳：$|e_x| \le 3.5\text{ cm}$ 且 $|e_y| \le 3.8\text{ cm}$（面正对放宽到 $4.5\text{ cm}$）且 $|e_\psi| \le 5.5^\circ$（面正对 $6.5^\circ$）。
  - 唤醒再跟：需满足停步满 `0.6 s` 后且误差突破宽门限（`wake_tol_x=5.5 cm`, `wake_tol_y=8.5 cm`, `wake_tol_yaw=12°`）。
  - 保持稳停 `hold_s = 1.2 s` 即锁定成功。
- **分区解耦与速度规划**：
  - **大偏角保护**：远距 `|brg| > 38°` 且 `e_x > 0` 时令 $v_x = 0$，优先转向与横移防止目标滑出水平 FOV。
  - **斜向余弦衰减**：$v_x^{\text{cmd}} = f_{\text{floor}}(k_{p,x} \cdot e_x \cos\beta)$，近距（`X <= 0.52 m`）限速 `max_vx = 0.15 m/s`。
  - **近距（`X <= 0.48 m`）横移/转向严格解耦**：设角门限 `yaw_gate = 7°`（面正对）或 `22°`（方位跟踪）——超门限只发 `vyaw`（`vy = 0`），门限内只发 `vy`（`vyaw = 0`），彻底杜绝近距双足反弹。
  - **斜率限幅**：按周期 `dt` 限制加速度（$\dot{v}_x \le 0.70$, $\dot{v}_y \le 0.60$, $\dot{\omega}_z \le 1.50$），停步时归零。

#### 2）阶段 3：宽距慢速 6 步夹取轨迹规划（[arm_controller.py](../arm_controller.py#L484-L680)）
- **最小冲击余弦规划 + 自适应角速度上限**：
  给定当前关节角 $q_0$ 与目标 $q_1$，计算最大单关节行程 $\Delta q_{\max} = \|q_1 - q_0\|_\infty$。因余弦曲线 $s(t) = \frac{1}{2}(1-\cos(\pi t/T))$ 的峰值速度为 $\frac{\pi}{2}\frac{\Delta q_{\max}}{T}$，强行拉长实际时长：
  $$T_{\text{eff}} = \max\!\left(T_{\text{req}},\;\frac{\pi \cdot \Delta q_{\max}}{2 \cdot \omega_{\max}}\right), \qquad \omega_{\max} = 0.35\text{ rad/s}$$
  同时在运动中以同等余弦曲线平滑插值关节刚度 $K_p$、腰部后仰补偿 `waist_pitch_comp` 以及 Dex3-1 手指角度。
- **宽距避障点合成**：`get_wide_lift_pose()` 在示教 `pre_open` 基础上强制 `LeftShoulderRoll >= +0.28`, `LeftShoulderYaw >= +0.18`, `RightShoulderRoll <= -0.28`, `RightShoulderYaw <= -0.18`，确保双臂从箱体两侧外围绕行抬起而不从正面推箱。

#### 3）阶段 4：抱箱回原位多相导航规控（[loco_odom.py](../loco_odom.py#L319-L781)）
- **Stage 4a（`backup_straight`）**：以起退点朝向 $(\cos\psi_0, \sin\psi_0)$ 计算纯纵向后退投影 $d_{\text{back}} = -[\cos\psi_0(x-x_0) + \sin\psi_0(y-y_0)]$，恒速 `vx = -0.15 m/s, vy = 0`（仅当 `|eyaw| > 8°` 时微修航向），退满 `dist_m - 0.03 m` 即停。
- **Stage 4b（`walk_to_pose(mode="turn_and_walk")`）**（12.5 Hz 控制循环，`sleep(0.08)`）：
  - **Phase A（粗进近至 `dist <= 0.22 m`）**：计算目标方位角 $\psi_{\text{bearing}} = \text{atan2}(y_g - y, x_g - x)$ 与航向误差 $e_h = \text{wrap}(\psi_{\text{bearing}} - \psi)$；用 **`24° 进 / 10° 出`** 滞回锁在纯原地转向（`TURN`）与直线前行（`WALK`，`vx ∈ [0.13, 0.16]`）之间切换。
  - **Phase B（终段朝向对准）**：独立 25 s 预算，`|eyaw| < 25°` 时角速度封顶 `0.18 rad/s`，进入 `|eyaw| <= 6.5°` 后发送零速并保持 `0.5 s` 复核无惯性过冲。
  - **Phase C（转后二次位置闭合 + 防自绊）**：
    - 滞回停稳：进入 `CLOSE-HOLD` 阈值 `pos_tol = 0.09 m`，保持期退出阈值 `hold_exit_tol = 0.135 m`（吸收 `±3.5 cm` 停步头部晃动），满 `0.5 s` 结束。
    - 航向漂移 `> 11°` 时单独调航向（禁止叠发 `vy + vyaw`）。
    - 等比例斜向矢量速度：
      $$v_{\text{mag}} = \text{clip}(0.55 \cdot d,\; 0.15,\; 0.18), \qquad (v_x, v_y) = v_{\text{mag}} \cdot \frac{(e_{x,b}, e_{y,b})}{d}$$
    - **防绊脚前后错步保护**：若 `|ey_b| >= 0.05 m` 且 `|vy| >= 0.07` 但 `|vx| < 0.08`，强制注入纵向错步：
      $$v_x = \text{sign}(e_{x,b}\ \text{or}\ -1) \cdot 0.08\text{ m/s}, \qquad v_y = \text{sign}(e_{y,b}) \cdot \text{clip}(|v_y|, 0.13, 0.14)$$

---

## 六、端到端数据流与坐标系变换链

### 6.1 端到端全系统数据流图

```mermaid
flowchart LR
    subgraph SENSORS["物理传感器层"]
        ZED["ZED 2i 双目\nUSB3 V4L2 2560x720@30Hz"]
        MID["Livox Mid-360\nEthernet UDP 10Hz点云+200Hz IMU"]
        G1S["G1 主控状态 & Dex3-1\nCycloneDDS eth0"]
    end

    subgraph ROS1["ROS 1 Noetic 后台定位与融合进程"]
        LDRV["livox_ros_driver2\nPub /livox/lidar (CustomMsg)\nPub /livox/imu"]
        LIO["moto_map_builder (FAST-LIO2)\n含全局回环校正\nPub TF map->local->body"]
        BRG["lidar_pose_bridge.py\n原始点云桌面剔除+箱顶前沿提取\n全局map锚定+dx_bias自标定"]
    end

    subgraph CTRL["Python 控制主进程 (零 ROS 依赖)"]
        VIS["vision.py (ZedArucoDetector)\nIPPE消歧 / StereoSGBM\n输出 robot_body 3D位姿+法线"]
        LOCO["loco_odom.py (G1LocoOdom)\n融合 Mid-360位姿(优先)/腿部里程计\n收发UDP 18765/18766 + 导航状态机"]
        MAIN["任务主循环 (~15-30Hz跟踪 / 12.5Hz导航)\n5 / 6 / 7 / 8 脚本"]
        ARMC["arm_controller.py (50Hz发包线程)\n17关节余弦插值+腰锁+Dex3控指\n被动IMU/温度/电机安全看门狗"]
    end

    subgraph EXEC["执行器层"]
        MBL["G1 Sport RPC 7105\n下肢步态与平衡 (0..11)"]
        MBA["rt/arm_sdk\n上肢17关节融合 (12..28)"]
        DEX["rt/dex3/{left,right}/cmd\n双灵巧手14关节"]
    end

    ZED -->|"YUYV左半帧"| VIS
    MID -->|"UDP 56301/56401"| LDRV
    LDRV -->|"/livox/lidar + /livox/imu"| LIO
    LDRV -->|"/livox/lidar (min_r=0.10m)"| BRG
    LIO -->|"TF map->body"| BRG

    BRG -->|"UDP 127.0.0.1:18765 @ 20Hz\nJSON: 位姿 + 融合box + face_yaw"| LOCO
    LOCO -->|"UDP 127.0.0.1:18766\nJSON: 相机ArUco Hint / clear"| BRG

    G1S -->|"rt/odommodestate"| LOCO
    G1S -->|"rt/lf/lowstate (20Hz) + bmsstate"| ARMC
    G1S -->|"rt/dex3/*/state (按需Read)"| ARMC

    VIS -->|"BoxDetection (CAM)"| MAIN
    LOCO -->|"Pose2D + LiDAR Box"| MAIN
    MAIN -->|"Send Hint / SetVelocity"| LOCO
    MAIN -->|"动作序列触发"| ARMC

    LOCO -->|"DDS RPC 7105"| MBL
    ARMC -->|"DDS 50Hz + CRC32"| MBA
    ARMC -->|"DDS 50Hz mode=j|0x90"| DEX
```

### 6.2 全链路坐标系定义与数学变换链

本系统共涉及 **5 个坐标系**，所有变换均已通过实机行列式检验（$\det(R)=+1$）与往返闭环验证：

| 坐标系名称 | 坐标轴约定 | 原点与物理含义 |
| :--- | :--- | :--- |
| **1. 像素系 `(u, v)`** | `+u` 右、`+v` 下 | ZED 2i 原始左半帧 `1280×720` |
| **2. 相机光学系 `cam_opt`** | `+X` 右、`+Y` 下、`+Z` 前 | ZED 2i 左目光学中心（相对水平面向下俯 `17.66°`） |
| **3. 雷达原始系 `livox_frame / body`** | `+X` 前、`+Y` 右、`+Z` 下 | 倒装在 G1 头顶的 Livox Mid-360 物理原点 |
| **4. 机器人机身系 `robot_body`** | `+X` 前、`+Y` 左、`+Z` 上 | 与 `LocoClient.SetVelocity(vx, vy, vyaw)` 方向完全一致的机身系 |
| **5. 全局世界系 `map` 与水平机身系 `body_level`** | `map`: `+Z` 竖直朝上（重力对齐）；`body_level`: 消除俯仰/横滚后的水平 `+X前/+Y左/+Z上` | FAST-LIO2 初始化静止 2 秒对齐重力建立的漂移极小全局坐标 |

**完整变换公式链**：
1. **单目 ArUco 3D 定位（像素 → 相机 → 机身）**：
   $$p_{\text{body}} = \underbrace{\operatorname{diag}(1, -1, -1, 1)}_{R_x(\pi)} \cdot T_{\text{lidar}\leftarrow\text{cam}} \cdot p_{\text{cam}}$$
   其中 `flip_yz = diag(1, -1, -1, 1)` 将倒装的 `livox_frame` 翻正为 `robot_body`（`det = +1` 为合法三维旋转）。
2. **原始 Mid-360 点云到机器人机身系**：
   $$p_{\text{robot}} = (p_{\text{livox}}.x,\; -p_{\text{livox}}.y,\; -p_{\text{livox}}.z)$$
3. **机身点投影到全局 `map` 系锚定**：
   由 FAST-LIO2 TF `map -> body` 得到 $(R_{\text{mb}}, t_{\text{mb}})$：
   $$p_{\text{map}} = R_{\text{mb}} \begin{bmatrix} x_r \\ -y_r \\ -z_r \end{bmatrix} + t_{\text{mb}}$$
4. **机身水平航向角提取**：
   由于 $T_{\text{body}\leftarrow\text{base}} = R_x(\pi)$ 保持第 0 列（`+X` 前向轴）不变，故 `T_map_base` 与 `T_map_body` 具有完全相同的第一列，水平航向（绕 `map +Z_up` 逆时针为正）直接为：
   $$\psi_{\text{mb}} = \operatorname{atan2}\!\left(R_{\text{mb}}[1, 0],\; R_{\text{mb}}[0, 0]\right)$$
5. **全局锚点反投影回重力水平机身系 `body_level`**（消除走路 `±3°~5°` 机身俯仰带来的 `±4 cm` 距离抖动）：
   $$p_{\text{level}} = \begin{bmatrix} \cos\psi_{\text{mb}} & \sin\psi_{\text{mb}} & 0 \\ -\sin\psi_{\text{mb}} & \cos\psi_{\text{mb}} & 0 \\ 0 & 0 & 1 \end{bmatrix} (p_{\text{map}} - t_{\text{mb}})$$
6. **回原位世界误差转机身控制误差**：
   $$\begin{bmatrix} e_{x,b} \\ e_{y,b} \end{bmatrix} = \begin{bmatrix} \cos\psi & \sin\psi \\ -\sin\psi & \cos\psi \end{bmatrix} \begin{bmatrix} x_{\text{goal}} - x \\ y_{\text{goal}} - y \end{bmatrix}$$

### 6.3 多进程/多线程运行频率一览

| 进程 / 线程 | 运行频率 | 核心职责 |
| :--- | :---: | :--- |
| `livox_ros_driver2_node` | 10 Hz 点云 / 200 Hz IMU | 接收 Mid-360 UDP 包，发布 `/livox/lidar` 与 `/livox/imu` |
| `moto_map_builder`（FAST-LIO2） | 20 Hz 局部 / 1 Hz 回环 | 激光-IMU 紧耦合状态估计 + ICP 全局回环，广播 TF `map->local->body` |
| `lidar_pose_bridge.py` 主循环 | **20 Hz** | 查 TF `map->body`，打包位姿与融合箱坐标经 UDP `18765` 广播 |
| `lidar_pose_bridge.py` 点云回调 / Hint 线程 | 10 Hz / 事件驱动 | 原始点云箱顶前沿提取（`<4 ms/帧`）；接收 UDP `18766` 相机 Hint |
| 主控跟踪循环（`5` / `6` / `8` Stage 2） | **~15–30 Hz** | 读 ZED 2i 帧 → ArUco/雷达融合 → 速度规划 → 调 `SetVelocity` |
| 主控导航循环（`loco_odom.walk_to_pose`） | **12.5 Hz**（`80 ms`） | 闭环回原位控制 + 每 `0.6 s` 查一次 `FSM_ID` + 写 CSV 波形 |
| `G1ArmController._publish_loop` | **50 Hz**（`20 ms`） | 持续发 `rt/arm_sdk`（17 关节 + CRC32）与 `rt/dex3/{l,r}/cmd` |
| `rt/lf/lowstate` & `rt/lf/bmsstate` 回调 | **20 Hz** / 低频 | 更新 IMU、29 关节角、腿部故障字与电量，零 GIL 争抢 |
| `rt/dex3/{left,right}/state` 读取 | **按需 `Read()`** | 启动初始化、示教及每 `0.5 s` 温度检查时拉取，避免 1600 Hz 回调 |

---

## 七、全链路通信协议详解（Communication Protocols）

### 7.1 通信协议时序与边界拓扑

```mermaid
sequenceDiagram
    participant Mac as 开发机 (SSH)
    participant OrinCtrl as Orin Python 控制进程
    participant Bridge as Orin ROS1 Bridge (Noetic)
    participant Mid360 as Livox Mid-360 (.120)
    participant ZED as ZED 2i (USB3)
    participant G1MB as G1 主控板 (.161)

    Mac->>OrinCtrl: Tailscale WireGuard (IPv6) + SSH Ed25519 / SCP 同步与启动
    Mid360->>Bridge: Ethernet UDP (56301点云 / 56401 IMU) -> TCPROS (/livox/lidar, /tf)
    ZED->>OrinCtrl: USB 3.0 UVC / V4L2 (YUYV 2560x720@30fps)

    loop 阶段 2: 视觉+雷达融合跟踪 (15-30Hz)
        OrinCtrl->>Bridge: Localhost UDP 127.0.0.1:18766 (JSON Hint: bx,by,bz,face_yaw,reproj)
        Bridge->>OrinCtrl: Localhost UDP 127.0.0.1:18765 @ 20Hz (JSON: map pose + fused box)
        OrinCtrl->>G1MB: CycloneDDS RPC (service="sport", API 7105 SetVelocity, dur=0.35s)
        G1MB-->>OrinCtrl: CycloneDDS RPC Response (code=0)
    end

    loop 阶段 3-5: 上肢夹取 + 抱箱回原位 (50Hz Arm + 12.5Hz Nav)
        G1MB-->>OrinCtrl: CycloneDDS Pub: rt/lf/lowstate (20Hz), rt/odommodestate, rt/lf/bmsstate
        OrinCtrl->>G1MB: CycloneDDS Pub @ 50Hz: rt/arm_sdk (LowCmd_ 17关节 + w + CRC32)
        OrinCtrl->>G1MB: CycloneDDS Pub @ 50Hz: rt/dex3/{left,right}/cmd (HandCmd_ mode=j|0x90)
        OrinCtrl->>G1MB: CycloneDDS RPC 7001/7002 (状态稳态检查) & 7105 (回原位速度)
    end
```

### 7.2 七层全链路通信协议明细表

| 链路层级 | 通信两端 | 物理层 / 传输协议 | 端口 / 话题 / 设备路径 | 数据格式与关键协议字段 |
| :--- | :--- | :--- | :--- | :--- |
| **1. 跨网开发运维** | Mac ↔ Jetson Orin | Tailscale WireGuard VPN + TCP/22 OpenSSH | `<DEV_PC_VPN_IP>` ↔ `<ROBOT_VPN_IP>`（`utun6`） | Ed25519 免密认证，SCP 代码同步，延迟 10–14 ms |
| **2. 相机采集总线** | ZED 2i ↔ `vision.py` | USB 3.0 UVC / Linux V4L2 (`CAP_V4L2`) | `/dev/v4l/by-id/usb-Technologies__Inc._ZED_2i_OV0001-video-index0`（`/dev/video0`） | FourCC `YUYV` 裸流，并排双目 `2560×720@30fps`（左/右各 `1280×720`） |
| **3. 激光雷达以太网** | Mid-360 ↔ `livox_ros_driver2` | Ethernet `eth0` UDP（`192.168.123.0/24`） | `.120` ↔ `.164`：控制 `56100/56101`、推送 `56200/56201`、点云 `56300→56301`、IMU `56400→56401` | Livox SDK2 二进制协议（`lidar_type: 8`, `pcl_data_type: 1`） |
| **4. ROS 1 内部通信** | `livox_ros_driver2` ↔ `moto_map_builder` ↔ `lidar_pose_bridge` | ROS 1 Noetic XML-RPC + TCPROS | `ROS_MASTER_URI=http://localhost:11311`<br>`/livox/lidar` (`CustomMsg`)<br>`/livox/imu` (`Imu`)<br>`/body_cloud` (`PointCloud2`)<br>`/tf` (`map->local->body`) | `xfer_format=1` 保留每个点精确时间戳与近距 `0.10 m` 原始点；TF2 5 s 缓存实时查询 |
| **5. 跨生态本地桥** | `lidar_pose_bridge.py` ↔ `loco_odom.py` | Localhost UDP (`AF_INET, SOCK_DGRAM`) | `127.0.0.1:18765`（20 Hz 下行，`SO_REUSEADDR \| SO_REUSEPORT`）<br>`127.0.0.1:18766`（事件驱动上行） | **下行 JSON (`18765`)**：`{x, y, z, yaw, ts, ros_stamp, source:"mid360_lio", box:{x, y, z, source:"mid360_cloud"\|"mid360_lio", pts, cam_age_s, last_cam_x, dx_bias, face_yaw_err, face_yaw_valid}}`<br>**上行 JSON (`18766`)**：`{bx, by, bz, ts, face_yaw_rad, reproj_err, normal_z, edge_margin_px}` 或 `{"clear": true}` |
| **6. 宇树 CycloneDDS Pub/Sub** | Orin Python ↔ G1 主控板 | Eclipse CycloneDDS（Domain `0`，绑定 `eth0` `192.168.123.164 ↔ .161`） | **Sub**: `rt/lf/lowstate` (`LowState_`, 20Hz)、`rt/lf/bmsstate` (`BmsState_`)、`rt/odommodestate` (`SportModeState_`)、`rt/dex3/{left,right}/state` (`HandState_`, 按需 `Read`)<br>**Pub**: `rt/arm_sdk` (`LowCmd_`, 50Hz)、`rt/dex3/{left,right}/cmd` (`HandCmd_`, 50Hz) | IDL 序列化（`unitree_hg` / `unitree_go`）；`rt/arm_sdk` 必须携带 `crc_aarch64.so` 计算的 `CRC32`；Dex3 电机控制字 `mode = j \| 0x90`（ID `0..6` + 使能 `0x10` + 超时守护 `0x80`） |
| **7. 宇树 DDS-RPC** | `LocoClient` ↔ `sport` 服务 | Unitree RPC over CycloneDDS（`Request_` / `Response_` 主题对，API `1.0.0.0`） | Service Name: `"sport"`<br>查询：`7001 GetFsmId`、`7002 GetFsmMode`、`7003 GetBalanceMode`<br>控制：`7101 SetFsmId`、`7105 SetVelocity` | `RequestHeader` 包含 `monotonic_ns` 请求 ID、`api_id`、`lease`、`policy`；参数为 JSON 字符串（如 `{"velocity":[vx,vy,vyaw],"duration":0.35}`）；返回码：`0`=成功、`3102`=调试模式服务暂停、`3104`=客户端超时、`7301`=当前固件/状态不支持该查询 |

---

## 八、项目资产索引与向调试模式（本地 WBC）的演进路线

### 8.1 代码与文档资产清单（本机与机载 17 个核心文件 100% MD5 一致）

| 类别 | 文件（点击直达） | 核心功能说明 |
| :--- | :--- | :--- |
| **核心配置与文档** | [config.json](../config.json) | 相机内外参、双目参数、ArUco/StereoBox 阈值、导航增益、腰锁与 5 组已示教双臂+Dex3-1 姿态 |
| | [REVIEW_NOTES.md](../REVIEW_NOTES.md) / [README.md](../README.md) / [MUJOCO_SIM_GUIDE.md](../MUJOCO_SIM_GUIDE.md) | 简洁版速查复盘、项目使用说明、GR00T-WBC MuJoCo 仿真指南 |
| **底层驱动与融合模块** | [vision.py](../vision.py) | ZED 2i V4L2 采集 + ArUco IPPE 消歧 + StereoSGBM 3D 无码检测 + 雷相外参转换 |
| | [lidar_pose_bridge.py](../lidar_pose_bridge.py) | ROS 1 Mid-360 FAST-LIO2 位姿 + 原始 `/livox/lidar` 箱顶前沿提取 + UDP `18765/18766` 双工桥 |
| | [mid360_lio.launch](../mid360_lio.launch) / [start_lidar_odom.sh](../start_lidar_odom.sh) | 轻量级 Mid-360 + FAST-LIO2 启动脚本（不占 ZED 2i，支持 `--status` / `--stop`） |
| | [loco_odom.py](../loco_odom.py) | `LocoClient` RPC 短租期封装 + Mid-360 自动拉起/融合 + `backup_straight` + `walk_to_pose` (Phase A/B/C + 防自绊) |
| | [arm_controller.py](../arm_controller.py) | 50 Hz `rt/arm_sdk` 17 关节锁腰控制器 + Dex3-1 双手控制 + 限速/余弦插值 + 被动安全看门狗 |
| **标定与单测脚本** | [0_generate_aruco.py](../0_generate_aruco.py) / [1_test_vision.py](../1_test_vision.py) | 生成 300 DPI 6 联 A4 标定板 PNG/PDF；实时视觉检测验收（零运动） |
| | [2_teach_arm_poses.py](../2_teach_arm_poses.py) / [3_test_arm_sequence.py](../3_test_arm_sequence.py) | 阻尼模式手掰录点（双臂+Dex3-1）；原地 6 步独立夹取单测 |
| | [4_run_box_carry.py](../4_run_box_carry.py) / [5_follow_box.py](../5_follow_box.py) / [7_test_return_home.py](../7_test_return_home.py) | 初版静态进近搬箱；全向相机+雷达融合动态跟踪单测；独立回原位（支持 `--with-carry-arms`）单测 |
| **全流程主程序** | [6_follow_and_carry.py](../6_follow_and_carry.py) / [8_auto_box_carry.py](../8_auto_box_carry.py) | 半自动人工确认全流程；**全自动零回车端到端搬箱主程序** |

### 8.2 下一步：向调试模式（本地 WBC）迁移的衔接蓝图

基于 12/22 晚对机载 Orin 存量 WBC 资源的完整盘点（C++17 + ONNX Runtime 1.22.0 aarch64 已就绪），迁移至调试模式（`L2+R2`）时的架构边界非常清晰：

1. **直接复用（约 80% 工作量，零改动或极少改动）**：
   - `vision.py`、`lidar_pose_bridge.py`、`start_lidar_odom.sh`（视觉+原始雷达融合 + 厘米级定位）；
   - `config.json` 中已示教的 5 组双臂 + Dex3-1 姿态；
   - `arm_controller.py` 中的双 Dex3-1 灵巧手独立 DDS 通道与 6 步轨迹插值逻辑；
   - `5 / 6 / 7 / 8` 上层跟踪与回原位状态机。
2. **仅需替换的 2 处底层接口**：
   - 调试模式下 `LocoClient` 和原厂 `rt/arm_sdk` 均停止响应，本地 WBC 进程**唯一发布 `rt/lowcmd`** 控制全部 29 关节；
   - 在本地 WBC C++ 节点中开放两个轻量外部接口：
     1. 外部速度 UDP/DDS 订阅（替代 `loco_odom.py` 中的 `SetVelocity`）；
     2. 兼容订阅 `rt/arm_sdk` 话题并在 WBC 内部将其平滑覆写到 `15~28` 双臂关节（让现成 `arm_controller.py` 直接无缝复用）。
3. **两条实机落地路线（实测务必先挂保护绳）**：
   - **路线 A（最快验证）**：基于机载已编译好的 `~/wbc_fsm_g1`（`State_Loco` + `loco_0731.onnx`）补充上述外部速度与手臂覆写接口，验证普通 29-DoF 走路策略在 `lift_carry` 姿态下的抗偏心载荷稳态（风险在于该策略观测含全部 29 关节，抬臂可能超出训练分布）。
   - **路线 B（面向搬箱的终极稳态）**：若路线 A 抱箱走路发飘，在相同框架内直接替换为**上下肢解耦操作型 WBC**（如 **HOMIE** 或 **GR00T-WholeBodyControl** 预训练 ONNX 下肢策略），天生支持任意上肢姿态、偏心负载与下蹲高度调节，而本套 `g1_box_carry` 的感知、融合、定位与规控状态机仍可 100% 沿用。
