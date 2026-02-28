"""
测试主动悬架Python模型
"""

import sys
sys.path.insert(0, '.')

from ActiveSuspension_wrapper import ActiveSuspensionPython, SuspensionOutput
import numpy as np
import matplotlib.pyplot as plt


def test_suspension():
    """测试悬挂模型"""
    suspension = ActiveSuspensionPython()

    # 模拟参数
    dt = 0.01  # 10ms
    duration = 10.0  # 10秒
    steps = int(duration / dt)

    # 存储数据
    time = []
    height_fl = []
    height_fr = []
    force_fl = []
    force_fr = []
    roll_bar = []

    # 模拟场景：转弯
    for i in range(steps):
        t = i * dt

        # 逐渐增加转向角和横向加速度
        if t < 2:
            steering = 0.0
            lat_accel = 0.0
        elif t < 4:
            steering = 45.0 * (t - 2) / 2.0
            lat_accel = 3.5 * (t - 2) / 2.0
        elif t < 6:
            steering = 45.0
            lat_accel = 3.5
        else:
            steering = 45.0 - 45.0 * (t - 6) / 4.0
            lat_accel = 3.5 - 3.5 * (t - 6) / 4.0

        # 模拟悬挂高度变化
        current_height_fl = 240.0 + lat_accel * 2.0
        current_height_fr = 240.0 - lat_accel * 2.0
        current_height_rl = 240.0 + lat_accel * 1.0
        current_height_rr = 240.0 - lat_accel * 1.0

        # 执行仿真
        output = suspension.step(
            brake_pressure=0.0,
            yaw_rate=lat_accel * 1.5,
            lateral_accel=lat_accel,
            longitudinal_accel=0.0,
            steering_angle=steering,
            steering_rate=50.0,
            vehicle_speed=60.0,
            accelerator_pedal=30.0,
            motor_torque=80.0,
            road_preview=[0.0, 0.0, 0.0, 0.0],
            driving_mode=1.0,
            tire_pressure_fl=2.3,
            tire_pressure_fr=2.3,
            suspension_height_fl=current_height_fl,
            suspension_height_fr=current_height_fr,
            suspension_height_rl=current_height_rl,
            suspension_height_rr=current_height_rr,
            body_pitch=lat_accel * 0.5,
            body_roll=lat_accel * 2.0,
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
        height_fl.append(current_height_fl)
        height_fr.append(current_height_fr)
        force_fl.append(output.force_fl)
        force_fr.append(output.force_fr)
        roll_bar.append(output.active_roll_bar_force)

    # 绘图
    fig, axes = plt.subplots(3, 1, figsize=(12, 10))

    # 悬挂高度
    axes[0].plot(time, height_fl, label='FL', linewidth=2)
    axes[0].plot(time, height_fr, label='FR', linewidth=2)
    axes[0].set_ylabel('Height (mm)')
    axes[0].set_title('Suspension Height')
    axes[0].legend()
    axes[0].grid(True)

    # 控制力
    axes[1].plot(time, force_fl, label='FL Force', linewidth=2)
    axes[1].plot(time, force_fr, label='FR Force', linewidth=2)
    axes[1].set_ylabel('Force (N)')
    axes[1].set_title('Suspension Control Force')
    axes[1].legend()
    axes[1].grid(True)

    # 主动稳定杆
    axes[2].plot(time, roll_bar, 'r-', linewidth=2)
    axes[2].set_xlabel('Time (s)')
    axes[2].set_ylabel('Force (Nm)')
    axes[2].set_title('Active Roll Bar Force')
    axes[2].grid(True)

    plt.tight_layout()
    plt.savefig('suspension_test.png', dpi=150)
    print("[OK] 测试结果图已保存: suspension_test.png")


if __name__ == "__main__":
    test_suspension()
