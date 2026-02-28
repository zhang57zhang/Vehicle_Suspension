"""
主动悬架Python包装器
作为FMU的替代方案，提供相同的接口
"""

import numpy as np
from typing import Dict, Any
from dataclasses import dataclass


@dataclass
class SuspensionState:
    """悬挂状态"""
    height_fl: float
    height_fr: float
    height_rl: float
    height_rr: float
    pitch: float
    roll: float
    pitch_rate: float
    roll_rate: float


@dataclass
class SuspensionOutput:
    """悬挂输出"""
    force_fl: float
    force_fr: float
    force_rl: float
    force_rr: float
    damper_stiffness_fl: float
    damper_stiffness_fr: float
    damper_stiffness_rl: float
    damper_stiffness_rr: float
    spring_stiffness_fl: float
    spring_stiffness_fr: float
    spring_stiffness_rl: float
    spring_stiffness_rr: float
    target_height_fl: float
    target_height_fr: float
    target_height_rl: float
    target_height_rr: float
    mode: float
    active_roll_bar_force: float


class ActiveSuspensionPython:
    """主动悬架Python实现（替代FMU）"""

    def __init__(self):
        # 参数
        self.mass_body = 1500.0
        self.mass_unsprung = 50.0
        self.spring_stiffness_nominal = 30000.0
        self.damper_stiffness_nominal = 3000.0
        self.max_suspension_force = 2000.0
        self.max_roll_bar_force = 5000.0

        # 滤波器状态
        self.filter_state_lat = 0.0
        self.filter_state_long = 0.0
        self.filter_tau = 0.1

        # 输出
        self.output = SuspensionOutput(
            force_fl=0.0, force_fr=0.0, force_rl=0.0, force_rr=0.0,
            damper_stiffness_fl=0.0, damper_stiffness_fr=0.0,
            damper_stiffness_rl=0.0, damper_stiffness_rr=0.0,
            spring_stiffness_fl=0.0, spring_stiffness_fr=0.0,
            spring_stiffness_rl=0.0, spring_stiffness_rr=0.0,
            target_height_fl=0.0, target_height_fr=0.0,
            target_height_rl=0.0, target_height_rr=0.0,
            mode=0.0, active_roll_bar_force=0.0
        )

    def reset(self):
        """重置模型状态"""
        self.filter_state_lat = 0.0
        self.filter_state_long = 0.0

    def step(self,
             brake_pressure: float,
             yaw_rate: float,
             lateral_accel: float,
             longitudinal_accel: float,
             steering_angle: float,
             steering_rate: float,
             vehicle_speed: float,
             accelerator_pedal: float,
             motor_torque: float,
             road_preview: list,
             driving_mode: float,
             tire_pressure_fl: float,
             tire_pressure_fr: float,
             suspension_height_fl: float,
             suspension_height_fr: float,
             suspension_height_rl: float,
             suspension_height_rr: float,
             body_pitch: float,
             body_roll: float,
             body_pitch_rate: float,
             body_roll_rate: float,
             wheel_load_fl: float,
             wheel_load_fr: float,
             wheel_load_rl: float,
             wheel_load_rr: float,
             dt: float = 0.01) -> SuspensionOutput:
        """
        执行仿真步

        Args:
            dt: 时间步长（秒）

        Returns:
            SuspensionOutput: 悬挂输出
        """
        # 1. 信号滤波
        lateral_accel_filtered = self._low_pass_filter(lateral_accel,
                                                    self.filter_state_lat, dt)
        self.filter_state_lat = lateral_accel_filtered

        longitudinal_accel_filtered = self._low_pass_filter(longitudinal_accel,
                                                       self.filter_state_long, dt)
        self.filter_state_long = longitudinal_accel_filtered

        # 2. 目标高度计算
        target_body_height = self._calculate_target_height(
            vehicle_speed, driving_mode, longitudinal_accel_filtered)

        # 3. 高度控制
        height_error = [
            target_body_height[0] - suspension_height_fl,
            target_body_height[1] - suspension_height_fr,
            target_body_height[2] - suspension_height_rl,
            target_body_height[3] - suspension_height_rr
        ]

        # 4. 侧倾补偿
        roll_compensation = (lateral_accel_filtered * 1000 +
                          steering_angle * 10)
        roll_compensation = self._clamp(roll_compensation,
                                      -self.max_roll_bar_force,
                                      self.max_roll_bar_force)

        # 5. 阻尼和刚度调节
        stiffness_adj, damping_adj = self._calculate_adjustment(
            driving_mode, tire_pressure_fl, tire_pressure_fr)

        # 6. 路面预判补偿
        road_comp = self._calculate_road_compensation(
            road_preview, driving_mode)

        # 7. 悬挂控制力
        suspension_force = self._calculate_suspension_force(
            height_error, body_pitch_rate, roll_compensation,
            road_comp, dt)

        # 更新输出
        self.output.force_fl = suspension_force[0]
        self.output.force_fr = suspension_force[1]
        self.output.force_rl = suspension_force[2]
        self.output.force_rr = suspension_force[3]

        self.output.damper_stiffness_fl = (
            self.damper_stiffness_nominal * damping_adj[0])
        self.output.damper_stiffness_fr = (
            self.damper_stiffness_nominal * damping_adj[1])
        self.output.damper_stiffness_rl = (
            self.damper_stiffness_nominal * damping_adj[2])
        self.output.damper_stiffness_rr = (
            self.damper_stiffness_nominal * damping_adj[3])

        self.output.spring_stiffness_fl = (
            self.spring_stiffness_nominal * stiffness_adj[0])
        self.output.spring_stiffness_fr = (
            self.spring_stiffness_nominal * stiffness_adj[1])
        self.output.spring_stiffness_rl = (
            self.spring_stiffness_nominal * stiffness_adj[2])
        self.output.spring_stiffness_rr = (
            self.spring_stiffness_nominal * stiffness_adj[3])

        self.output.target_height_fl = target_body_height[0]
        self.output.target_height_fr = target_body_height[1]
        self.output.target_height_rl = target_body_height[2]
        self.output.target_height_rr = target_body_height[3]

        self.output.mode = driving_mode
        self.output.active_roll_bar_force = roll_compensation

        return self.output

    def _low_pass_filter(self, x: float, state: float, dt: float) -> float:
        """一阶低通滤波器"""
        alpha = dt / (self.filter_tau + dt)
        return state + alpha * (x - state)

    def _clamp(self, x: float, min_val: float, max_val: float) -> float:
        """限幅函数"""
        return max(min_val, min(max_val, x))

    def _calculate_target_height(self, speed: float, mode: float,
                                accel: float) -> list:
        """计算目标高度"""
        if speed < 60:
            base_height = 260.0
        elif speed < 120:
            base_height = 240.0
        else:
            base_height = 220.0

        # 驾驶模式调节
        if mode == 0:  # Comfort
            base_height -= 5.0
        elif mode == 2:  # Sport
            base_height -= 15.0
        elif mode == 3:  # Offroad
            base_height += 40.0

        # 俯仰补偿
        pitch_comp = accel * 20.0

        return [
            base_height - pitch_comp,  # FL
            base_height - pitch_comp,  # FR
            base_height + pitch_comp,  # RL
            base_height + pitch_comp   # RR
        ]

    def _calculate_adjustment(self, mode: float,
                            tire_fl: float, tire_fr: float):
        """计算刚度和阻尼调节系数"""
        if mode == 0:  # Comfort
            stiffness = [0.7, 0.7, 0.7, 0.7]
            damping = [0.6, 0.6, 0.6, 0.6]
        elif mode == 1:  # Normal
            stiffness = [1.0, 1.0, 1.0, 1.0]
            damping = [1.0, 1.0, 1.0, 1.0]
        elif mode == 2:  # Sport
            stiffness = [1.3, 1.3, 1.3, 1.3]
            damping = [1.4, 1.4, 1.4, 1.4]
        else:  # Auto/Offroad
            stiffness = [1.0, 1.0, 1.0, 1.0]
            damping = [1.0, 1.0, 1.0, 1.0]

        # 轮胎压力补偿
        if tire_fl < 2.0:
            stiffness[0] *= 0.9
            damping[0] *= 1.1
        if tire_fr < 2.0:
            stiffness[1] *= 0.9
            damping[1] *= 1.1

        return stiffness, damping

    def _calculate_road_compensation(self, road_preview: list,
                                    mode: float) -> list:
        """计算路面补偿"""
        compensation = [0.0, 0.0, 0.0, 0.0]

        if mode == 4:  # Auto模式
            for i in range(4):
                for j in range(4):
                    compensation[i] += road_preview[j] * (10 - j * 2)
                compensation[i] = self._clamp(compensation[i],
                                             -500.0, 500.0)

        return compensation

    def _calculate_suspension_force(self, height_error: list,
                                    pitch_rate: float,
                                    roll_comp: float,
                                    road_comp: list,
                                    dt: float) -> list:
        """计算悬挂控制力"""
        force = []

        # 前轮
        force.append(height_error[0] * 500 + pitch_rate * 50 +
                   roll_comp * 0.25 + road_comp[0])  # FL
        force.append(height_error[1] * 500 + pitch_rate * 50 -
                   roll_comp * 0.25 + road_comp[1])  # FR

        # 后轮
        force.append(height_error[2] * 500 - pitch_rate * 50 +
                   roll_comp * 0.25 + road_comp[2])  # RL
        force.append(height_error[3] * 500 - pitch_rate * 50 -
                   roll_comp * 0.25 + road_comp[3])  # RR

        # 限幅
        for i in range(4):
            force[i] = self._clamp(force[i],
                                 -self.max_suspension_force,
                                 self.max_suspension_force)

        return force


if __name__ == "__main__":
    # 测试
    suspension = ActiveSuspensionPython()

    # 模拟一步
    output = suspension.step(
        brake_pressure=50.0,
        yaw_rate=5.5,
        lateral_accel=3.5,
        longitudinal_accel=2.5,
        steering_angle=45.0,
        steering_rate=50.0,
        vehicle_speed=80.0,
        accelerator_pedal=60.0,
        motor_torque=150.0,
        road_preview=[10.0, 20.0, 15.0, 5.0],
        driving_mode=1.0,  # Normal
        tire_pressure_fl=2.3,
        tire_pressure_fr=2.3,
        suspension_height_fl=240.0,
        suspension_height_fr=240.0,
        suspension_height_rl=240.0,
        suspension_height_rr=240.0,
        body_pitch=0.5,
        body_roll=1.0,
        body_pitch_rate=5.0,
        body_roll_rate=8.0,
        wheel_load_fl=3000.0,
        wheel_load_fr=3000.0,
        wheel_load_rl=3000.0,
        wheel_load_rr=3000.0,
        dt=0.01
    )

    print("主动悬架输出:")
    print(f"  控制力: FL={output.force_fl:.1f}N, "
          f"FR={output.force_fr:.1f}N, "
          f"RL={output.force_rl:.1f}N, "
          f"RR={output.force_rr:.1f}N")
    print(f"  阻尼刚度: FL={output.damper_stiffness_fl:.0f}Ns/m, "
          f"FR={output.damper_stiffness_fr:.0f}Ns/m")
    print(f"  弹簧刚度: FL={output.spring_stiffness_fl:.0f}N/m, "
          f"FR={output.spring_stiffness_fr:.0f}N/m")
    print(f"  主动稳定杆力: {output.active_roll_bar_force:.1f}Nm")
