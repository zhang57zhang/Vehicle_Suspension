"""
主动悬架多场景测试
"""

import sys
sys.path.insert(0, '../fmu')

from ActiveSuspension_wrapper import ActiveSuspensionPython
import numpy as np
import matplotlib.pyplot as plt


def test_brake_dive():
    """测试制动点头（Brake Dive）"""
    print("\n" + "="*70)
    print("场景1: 制动点头测试")
    print("="*70)

    suspension = ActiveSuspensionPython()

    dt = 0.01
    duration = 8.0
    steps = int(duration / dt)

    time = []
    brake_pressure = []
    long_accel = []
    height_fl = []
    height_fr = []
    pitch = []
    force_fl = []
    force_fr = []

    # 模拟制动场景
    for i in range(steps):
        t = i * dt

        # 制动压力曲线
        if t < 1:
            current_brake = 0.0
            current_accel = 0.0
        elif t < 2:
            # 逐渐制动
            current_brake = 100.0 * (t - 1)
            current_accel = -8.0 * (t - 1)
        elif t < 4:
            # 保持制动
            current_brake = 100.0
            current_accel = -8.0
        else:
            # 释放制动
            current_brake = 100.0 - 100.0 * (t - 4) / 4
            current_accel = -8.0 + 8.0 * (t - 4) / 4

        # 模拟车身俯仰（制动点头）
        current_pitch = current_accel * 0.5
        current_height_fl = 240.0 + current_pitch * 10
        current_height_fr = 240.0 + current_pitch * 10
        current_height_rl = 240.0 - current_pitch * 10
        current_height_rr = 240.0 - current_pitch * 10

        # 执行仿真
        output = suspension.step(
            brake_pressure=current_brake,
            yaw_rate=0.0,
            lateral_accel=0.0,
            longitudinal_accel=current_accel,
            steering_angle=0.0,
            steering_rate=0.0,
            vehicle_speed=80.0,
            accelerator_pedal=0.0,
            motor_torque=0.0,
            road_preview=[0.0, 0.0, 0.0, 0.0],
            driving_mode=1.0,
            tire_pressure_fl=2.3,
            tire_pressure_fr=2.3,
            suspension_height_fl=current_height_fl,
            suspension_height_fr=current_height_fr,
            suspension_height_rl=current_height_rl,
            suspension_height_rr=current_height_rr,
            body_pitch=current_pitch,
            body_roll=0.0,
            body_pitch_rate=0.0,
            body_roll_rate=0.0,
            wheel_load_fl=3000.0,
            wheel_load_fr=3000.0,
            wheel_load_rl=3000.0,
            wheel_load_rr=3000.0,
            dt=dt
        )

        # 存储数据
        time.append(t)
        brake_pressure.append(current_brake)
        long_accel.append(current_accel)
        height_fl.append(current_height_fl)
        height_fr.append(current_height_fr)
        pitch.append(current_pitch)
        force_fl.append(output.force_fl)
        force_fr.append(output.force_fr)

    # 绘图
    fig, axes = plt.subplots(3, 1, figsize=(12, 10))

    axes[0].plot(time, brake_pressure, 'b-', linewidth=2, label='Brake Pressure (bar)')
    axes[0].set_ylabel('Pressure (bar)')
    axes[0].set_title('Brake Pressure')
    axes[0].legend()
    axes[0].grid(True)

    axes[1].plot(time, pitch, 'r-', linewidth=2, label='Body Pitch (deg)')
    axes[1].set_ylabel('Pitch (deg)')
    axes[1].set_title('Body Pitch (Brake Dive)')
    axes[1].legend()
    axes[1].grid(True)

    axes[2].plot(time, force_fl, 'g-', linewidth=2, label='FL Force (N)')
    axes[2].plot(time, force_fr, 'm-', linewidth=2, label='FR Force (N)')
    axes[2].set_xlabel('Time (s)')
    axes[2].set_ylabel('Force (N)')
    axes[2].set_title('Suspension Control Force')
    axes[2].legend()
    axes[2].grid(True)

    plt.tight_layout()
    plt.savefig('test_brake_dive.png', dpi=150)
    print("[OK] 制动点头测试完成: test_brake_dive.png")


def test_acceleration_squat():
    """测试加速抬头（Acceleration Squat）"""
    print("\n" + "="*70)
    print("场景2: 加速抬头测试")
    print("="*70)

    suspension = ActiveSuspensionPython()

    dt = 0.01
    duration = 8.0
    steps = int(duration / dt)

    time = []
    accelerator = []
    long_accel = []
    pitch = []
    force_rl = []
    force_rr = []

    # 模拟加速场景
    for i in range(steps):
        t = i * dt

        # 加速踏板曲线
        if t < 1:
            current_accelerator = 0.0
            current_accel = 0.0
        elif t < 2:
            # 逐渐加速
            current_accelerator = 80.0 * (t - 1)
            current_accel = 3.0 * (t - 1)
        elif t < 4:
            # 保持加速
            current_accelerator = 80.0
            current_accel = 3.0
        else:
            # 释放加速
            current_accelerator = 80.0 - 80.0 * (t - 4) / 4
            current_accel = 3.0 - 3.0 * (t - 4) / 4

        # 模拟车身俯仰（加速抬头）
        current_pitch = current_accel * 0.3
        current_height_fl = 240.0 + current_pitch * 5
        current_height_fr = 240.0 + current_pitch * 5
        current_height_rl = 240.0 - current_pitch * 5
        current_height_rr = 240.0 - current_pitch * 5

        # 执行仿真
        output = suspension.step(
            brake_pressure=0.0,
            yaw_rate=0.0,
            lateral_accel=0.0,
            longitudinal_accel=current_accel,
            steering_angle=0.0,
            steering_rate=0.0,
            vehicle_speed=60.0,
            accelerator_pedal=current_accelerator,
            motor_torque=150.0,
            road_preview=[0.0, 0.0, 0.0, 0.0],
            driving_mode=1.0,
            tire_pressure_fl=2.3,
            tire_pressure_fr=2.3,
            suspension_height_fl=current_height_fl,
            suspension_height_fr=current_height_fr,
            suspension_height_rl=current_height_rl,
            suspension_height_rr=current_height_rr,
            body_pitch=current_pitch,
            body_roll=0.0,
            body_pitch_rate=0.0,
            body_roll_rate=0.0,
            wheel_load_fl=3000.0,
            wheel_load_fr=3000.0,
            wheel_load_rl=3000.0,
            wheel_load_rr=3000.0,
            dt=dt
        )

        # 存储数据
        time.append(t)
        accelerator.append(current_accelerator)
        long_accel.append(current_accel)
        pitch.append(current_pitch)
        force_rl.append(output.force_rl)
        force_rr.append(output.force_rr)

    # 绘图
    fig, axes = plt.subplots(3, 1, figsize=(12, 10))

    axes[0].plot(time, accelerator, 'b-', linewidth=2, label='Accelerator (%)')
    axes[0].set_ylabel('Position (%)')
    axes[0].set_title('Accelerator Pedal')
    axes[0].legend()
    axes[0].grid(True)

    axes[1].plot(time, pitch, 'r-', linewidth=2, label='Body Pitch (deg)')
    axes[1].set_ylabel('Pitch (deg)')
    axes[1].set_title('Body Pitch (Acceleration Squat)')
    axes[1].legend()
    axes[1].grid(True)

    axes[2].plot(time, force_rl, 'g-', linewidth=2, label='RL Force (N)')
    axes[2].plot(time, force_rr, 'm-', linewidth=2, label='RR Force (N)')
    axes[2].set_xlabel('Time (s)')
    axes[2].set_ylabel('Force (N)')
    axes[2].set_title('Suspension Control Force')
    axes[2].legend()
    axes[2].grid(True)

    plt.tight_layout()
    plt.savefig('test_acceleration_squat.png', dpi=150)
    print("[OK] 加速抬头测试完成: test_acceleration_squat.png")


def test_driving_modes():
    """测试不同驾驶模式"""
    print("\n" + "="*70)
    print("场景3: 驾驶模式测试")
    print("="*70)

    modes = [
        (0, "Comfort", 60.0),
        (1, "Normal", 80.0),
        (2, "Sport", 100.0),
        (3, "Offroad", 30.0)
    ]

    for mode_val, mode_name, speed in modes:
        suspension = ActiveSuspensionPython()

        # 执行一步
        output = suspension.step(
            brake_pressure=0.0,
            yaw_rate=5.0,
            lateral_accel=3.5,
            longitudinal_accel=0.0,
            steering_angle=30.0,
            steering_rate=40.0,
            vehicle_speed=speed,
            accelerator_pedal=40.0,
            motor_torque=100.0,
            road_preview=[0.0, 0.0, 0.0, 0.0],
            driving_mode=float(mode_val),
            tire_pressure_fl=2.3,
            tire_pressure_fr=2.3,
            suspension_height_fl=240.0,
            suspension_height_fr=240.0,
            suspension_height_rl=240.0,
            suspension_height_rr=240.0,
            body_pitch=0.0,
            body_roll=1.5,
            body_pitch_rate=0.0,
            body_roll_rate=0.0,
            wheel_load_fl=3000.0,
            wheel_load_fr=3000.0,
            wheel_load_rl=3000.0,
            wheel_load_rr=3000.0,
            dt=0.01
        )

        print(f"\n{mode_name} 模式 (车速 {speed}km/h):")
        print(f"  弹簧刚度: FL={output.spring_stiffness_fl:.0f} N/m")
        print(f"  阻尼刚度: FL={output.damper_stiffness_fl:.0f} Ns/m")
        print(f"  目标高度: FL={output.target_height_fl:.0f} mm")
        print(f"  主动稳定杆: {output.active_roll_bar_force:.0f} Nm")


def test_road_preview():
    """测试路面预判功能"""
    print("\n" + "="*70)
    print("场景4: 路面预判测试")
    print("="*70)

    suspension = ActiveSuspensionPython()

    dt = 0.01
    duration = 10.0
    steps = int(duration / dt)

    time = []
    road_height = []
    force_fl = []
    body_pitch_rate = []

    # 模拟路面颠簸
    for i in range(steps):
        t = i * dt

        # 路面高度（模拟颠簸）
        if t < 3:
            road = [0.0, 0.0, 0.0, 0.0]
        elif t < 5:
            # 有颠簸
            road = [0.0, 10.0, 20.0, 15.0]
        elif t < 7:
            road = [0.0, 5.0, 10.0, 5.0]
        else:
            road = [0.0, 0.0, 0.0, 0.0]

        # 执行仿真（Auto模式启用路面预判）
        output = suspension.step(
            brake_pressure=0.0,
            yaw_rate=0.0,
            lateral_accel=0.0,
            longitudinal_accel=0.0,
            steering_angle=0.0,
            steering_rate=0.0,
            vehicle_speed=60.0,
            accelerator_pedal=30.0,
            motor_torque=80.0,
            road_preview=road,
            driving_mode=4.0,  # Auto模式
            tire_pressure_fl=2.3,
            tire_pressure_fr=2.3,
            suspension_height_fl=240.0,
            suspension_height_fr=240.0,
            suspension_height_rl=240.0,
            suspension_height_rr=240.0,
            body_pitch=0.0,
            body_roll=0.0,
            body_pitch_rate=0.0,
            body_roll_rate=0.0,
            wheel_load_fl=3000.0,
            wheel_load_fr=3000.0,
            wheel_load_rl=3000.0,
            wheel_load_rr=3000.0,
            dt=dt
        )

        # 存储数据
        time.append(t)
        road_height.append(road[2])  # 中间点
        force_fl.append(output.force_fl)
        body_pitch_rate.append(0.0)  # 输入的body_pitch_rate

    # 绘图
    fig, axes = plt.subplots(2, 1, figsize=(12, 8))

    axes[0].plot(time, road_height, 'b-', linewidth=2)
    axes[0].set_ylabel('Road Height (mm)')
    axes[0].set_title('Road Preview')
    axes[0].grid(True)

    axes[1].plot(time, force_fl, 'r-', linewidth=2)
    axes[1].set_xlabel('Time (s)')
    axes[1].set_ylabel('Force (N)')
    axes[1].set_title('Suspension Control Force (Road Preview Active)')
    axes[1].grid(True)

    # 删除body_pitch_rate的图表
    plt.delaxes(fig.axes[2]) if len(fig.axes) > 2 else None

    plt.tight_layout()
    plt.savefig('test_road_preview.png', dpi=150)
    print("[OK] 路面预判测试完成: test_road_preview.png")


def test_speed_adaptive():
    """测试车速自适应高度调节"""
    print("\n" + "="*70)
    print("场景5: 车速自适应高度调节")
    print("="*70)

    suspension = ActiveSuspensionPython()

    speeds = [30, 60, 90, 120, 150]

    print("\n不同车速下的目标高度:")
    for speed in speeds:
        output = suspension.step(
            brake_pressure=0.0,
            yaw_rate=0.0,
            lateral_accel=0.0,
            longitudinal_accel=0.0,
            steering_angle=0.0,
            steering_rate=0.0,
            vehicle_speed=float(speed),
            accelerator_pedal=30.0,
            motor_torque=80.0,
            road_preview=[0.0, 0.0, 0.0, 0.0],
            driving_mode=1.0,  # Normal模式
            tire_pressure_fl=2.3,
            tire_pressure_fr=2.3,
            suspension_height_fl=240.0,
            suspension_height_fr=240.0,
            suspension_height_rl=240.0,
            suspension_height_rr=240.0,
            body_pitch=0.0,
            body_roll=0.0,
            body_pitch_rate=0.0,
            body_roll_rate=0.0,
            wheel_load_fl=3000.0,
            wheel_load_fr=3000.0,
            wheel_load_rl=3000.0,
            wheel_load_rr=3000.0,
            dt=0.01
        )

        print(f"  车速 {speed:3d} km/h -> 目标高度 FL={output.target_height_fl:.0f} mm")


def main():
    """主函数"""
    print("="*70)
    print("主动悬架多场景测试")
    print("="*70)

    # 运行所有测试
    test_brake_dive()
    test_acceleration_squat()
    test_driving_modes()
    test_road_preview()
    test_speed_adaptive()

    print("\n" + "="*70)
    print("[OK] 所有测试完成")
    print("="*70)
    print("\n生成的图表:")
    print("  - test_brake_dive.png (制动点头)")
    print("  - test_acceleration_squat.png (加速抬头)")
    print("  - test_road_preview.png (路面预判)")


if __name__ == "__main__":
    main()
