#!/usr/bin/env python3
"""Step 2: Hand-guided teaching tool to record exact dual-arm + Dex3-1 hand poses into config.json.

Read-only on DDS (subscribes to rt/lowstate and rt/dex3/{left,right}/state ONLY; sends zero motor commands).
Put G1 right in front of the 75.5cm table with the 26.7x22.5x9.5cm box in place,
manually guide both arms (and Dex3-1 fingers) to each posture in Damp / safe supported state,
and press Enter to record.
"""

import argparse
import json
from pathlib import Path
import time

import numpy as np

from arm_controller import DEX3_NUM_JOINTS, G1ArmController, clamp_dex3_q


POSE_GUIDE = [
    ("home", "自然待机/行走起始臂姿（双臂收在身侧，远离桌面）"),
    ("pre_open", "双臂抬起到桌面上方并向两侧张开（宽度 > 30cm，避免碰箱子，手掌摊平）"),
    ("reach", "双臂前伸到箱子左右两侧（略留 2~3cm 间隙，尚未夹紧，不碰桌面，手掌摊平对正箱面）"),
    ("clamp", "双掌/小臂向内贴紧并夹住箱子两侧（可比实际箱宽再略微内收 1~1.5cm 形成柔性夹持力）"),
    ("lift_carry", "夹紧状态下垂直抬离桌面 12~15cm，并略向胸前收回（抱着行走的姿态）"),
]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path(__file__).resolve().parent / "config.json")
    parser.add_argument("--interface", type=str, default=None, help="Override DDS network interface (default from config)")
    parser.add_argument("--poses", nargs="+", default=None, help="Only re-record specific pose names")
    parser.add_argument("--hands-only", action="store_true", help="Only update Dex3-1 hand poses (keep existing arm poses)")
    parser.add_argument("--arms-only", action="store_true", help="Only update arm poses (keep existing Dex3-1 poses)")
    args = parser.parse_args()

    if args.hands_only and args.arms_only:
        raise SystemExit("Cannot set both --hands-only and --arms-only")

    cfg = json.loads(args.config.read_text(encoding="utf-8"))
    iface = args.interface or cfg.get("network_interface", "eth0")

    from unitree_sdk2py.core.channel import ChannelFactoryInitialize

    ChannelFactoryInitialize(0, iface)
    arm = G1ArmController(cfg, dry_run=True)
    arm.init()
    q0 = arm.wait_for_state(timeout_s=5.0)
    hq0 = arm.wait_for_hand_state(timeout_s=1.5)
    has_dex3 = hq0["left"] is not None and hq0["right"] is not None

    print(f"Connected to rt/lowstate on {iface}. Current 15 arm+waist_yaw joints:")
    print(" ", np.round(q0, 3).tolist())
    if has_dex3:
        print("Connected to rt/dex3/{left,right}/state (14 Dex3-1 hand joints):")
        print("  left :", np.round(hq0["left"], 3).tolist())
        print("  right:", np.round(hq0["right"], 3).tolist())
    else:
        print("Notice: Dex3-1 state not detected (left/right missing); will only record arm joints.")
        if args.hands_only:
            raise SystemExit("ERROR: --hands-only requested, but rt/dex3/{left,right}/state not received!")

    record_arms = not args.hands_only
    record_hands = (not args.arms_only) and has_dex3

    if record_hands:
        cfg.setdefault("dex3", {})
        cfg["dex3"]["enabled"] = True
        cfg["dex3"].setdefault("kp", 1.0)
        cfg["dex3"].setdefault("kd", 0.1)
        cfg["dex3"].setdefault(
            "joint_order",
            ["thumb_0", "thumb_1", "thumb_2", "middle_0", "middle_1", "index_0", "index_1"],
        )
        cfg["dex3"].setdefault("poses", {})

    targets = POSE_GUIDE
    if args.poses:
        wanted = set(args.poses)
        targets = [item for item in POSE_GUIDE if item[0] in wanted]
        if not targets:
            raise SystemExit(f"No matching pose names in {args.poses}. Valid: {[p[0] for p in POSE_GUIDE]}")

    mode_str = "仅手指 Dex3-1" if args.hands_only else ("仅双臂" if not record_hands else "双臂 15 关节 + 左右 Dex3-1 14 关节")
    print(f"\n=== 示教录点开始（{mode_str}，纯只读，不下发任何指令） ===")
    print("提示：若想某个姿态双手完全摊平张开，也可以直接输入 f 回车（自动写入 [0]*7 摊平手掌）。")

    for name, desc in targets:
        print(f"\n[{name}] {desc}")
        ans = input("摆好姿态后按 Enter 采样录制（f=记录当前臂姿+完全摊平手掌，s=跳过，q=退出不保存）: ").strip().lower()
        if ans == "q":
            print("已取消，未修改 config.json")
            return
        if ans == "s":
            print(f"跳过 {name}")
            continue

        arm_samples = []
        hl_samples = []
        hr_samples = []
        for _ in range(15):
            if record_arms:
                q = arm.get_current_arm_q()
                if q is not None:
                    arm_samples.append(q)
            if record_hands and ans != "f":
                hq = arm.get_current_hand_q()
                if hq["left"] is not None:
                    hl_samples.append(hq["left"])
                if hq["right"] is not None:
                    hr_samples.append(hq["right"])
            time.sleep(0.02)

        if record_arms and arm_samples:
            mean_q = np.mean(arm_samples, axis=0)
            rounded = [round(float(v), 4) for v in mean_q]
            cfg["arm"]["poses"][name] = rounded
            print(f"已录制 arm[{name}]: {rounded}")

        if record_hands:
            if ans == "f":
                l_rounded = [0.0] * DEX3_NUM_JOINTS
                r_rounded = [0.0] * DEX3_NUM_JOINTS
                print(f"已写入 dex3[{name}] 完全摊平手掌 ([0.0]*7)")
            else:
                l_mean = clamp_dex3_q("left", np.mean(hl_samples, axis=0))
                r_mean = clamp_dex3_q("right", np.mean(hr_samples, axis=0))
                l_rounded = [round(float(v), 4) for v in l_mean]
                r_rounded = [round(float(v), 4) for v in r_mean]
                print(f"已录制 dex3[{name}] left={l_rounded} | right={r_rounded}")
            cfg["dex3"]["poses"][name] = {"left": l_rounded, "right": r_rounded}

    if record_arms:
        cfg["arm"]["poses_calibrated"] = True
    backup = args.config.with_suffix(".json.bak")
    if not backup.exists():
        backup.write_text(args.config.read_text(encoding="utf-8"), encoding="utf-8")
    args.config.write_text(json.dumps(cfg, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"\n全部保存完成！已更新 {args.config}。")
    print("下一步请先空手运行: python3 3_test_arm_sequence.py --step-by-step")


if __name__ == "__main__":
    main()
