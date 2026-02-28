# 主动悬架仿真模型 - 用户指南

## 项目概述

本项目提供完整的主动悬架仿真模型，支持Python和FMU两种使用方式。模型基于1/4车辆模型，实现了CDC（连续阻尼控制）、高度调节、主动防侧倾、路面预判等先进功能。

---

## 快速开始

### 方式1：使用Python包装器（推荐，无需OpenModelica）

```python
from ActiveSuspension_wrapper import ActiveSuspensionPython

# 创建悬挂模型
suspension = ActiveSuspensionPython()

# 执行仿真步
output = suspension.step(
    # ESP信号
    brake_pressure=50.0,
    yaw_rate=5.5,
    lateral_accel=3.5,
    longitudinal_accel=2.5,

    # EPS信号
    steering_angle=30.0,
    steering_rate=40.0,

    # VCU信号
    vehicle_speed=80.0,
    accelerator_pedal=40.0,
    motor_torque=100.0,

    # ADAS信号
    road_preview=[0.0, 10.0, 5.0, 0.0],
    driving_mode=1.0,  # 0=Comfort, 1=Normal, 2=Sport, 3=Offroad, 4=Auto

    # TPMS信号
    tire_pressure_fl=2.3,
    tire_pressure_fr=2.3,

    # 悬挂状态
    suspension_height_fl=240.0,
    suspension_height_fr=240.0,
    suspension_height_rl=240.0,
    suspension_height_rr=240.0,
    body_pitch=0.5,
    body_roll=1.0,
    body_pitch_rate=5.0,
    body_roll_rate=8.0,

    # 轮载
    wheel_load_fl=3000.0,
    wheel_load_fr=3000.0,
    wheel_load_rl=3000.0,
    wheel_load_rr=3000.0,

    dt=0.01  # 时间步长(秒）
)

# 访问输出
print(f"控制力: FL={output.force_fl:.1f}N")
print(f"阻尼刚度: FL={output.damper_stiffness_fl:.0f}Ns/m")
print(f"主动稳定杆: {output.active_roll_bar_force:.1f}Nm")
```

### 方式2：使用FMU（需要OpenModelica）

```python
import fmpy

# 加载FMU
fmu = fmpy.load('ActiveSuspension.fmu')

# 获取模型信息
model_description = fmpy.read_model_description('ActiveSuspension.fmu')
print(f"模型名称: {model_description.modelName}")

# 创建FMU实例
fmu_instance = fmpy.instantiate_fmu(model_description)

# 设置输入值
fmu_instance.set_real([variable.vr for variable in model_description.modelVariables if variable.causality == 'input'], [...])

# 执行一步
fmu_instance.do_step(current_communication_point=0.0, communication_step_size=0.01)

# 获取输出值
outputs = fmu_instance.get_real([variable.vr for variable in model_description.modelVariables if variable.causality == 'output'])
```

---

## 输入信号说明

### ESP信号

| 信号名 | 类型 | 范围 | 单位 | 说明 |
|-------|------|------|-----|------|
| brake_pressure | Real | 0-200 | bar | 制动主缸压力 |
| yaw_rate | Real | -100 to 100 | deg/s | 偏航角速度 |
| lateral_accel | Real | -10 to 10 | m/s² | 横向加速度 |
| longitudinal_accel | Real | -10 to 10 | m/s² | 纵向加速度 |

### EPS信号

| 信号名 | 类型 | 范围 | 单位 | 说明 |
|-------|------|------|-----|------|
| steering_angle | Real | -1080 to 1080 | deg | 方向盘转角 |
| steering_rate | Real | -500 to 500 | deg/s | 转向角速度 |

### VCU信号

| 信号名 | 类型 | 范围 | 单位 | 说明 |
|-------|------|------|-----|------|
| vehicle_speed | Real | 0-200 | km/h | 车辆速度 |
| accelerator_pedal | Real | 0-100 | % | 加速踏板位置 |
| motor_torque | Real | -300 to 300 | Nm | 电机扭矩 |

### ADAS信号

| 信号名 | 类型 | 范围 | 单位 | 说明 |
|-------|------|------|-----|------|
| road_preview[4] | Real | -100 to 100 | mm | 路面预判（前方4m,8m,12m,16m） |
| driving_mode | Real | 0-4 | - | 驾驶模式 |

**驾驶模式定义:**
- 0: Comfort (舒适) - 柔软悬挂，最大舒适性
- 1: Normal (标准) - 平衡的悬挂特性
- 2: Sport (运动) - 高刚度，最大操控性
- 3: Offroad (越野) - 升高车身，最大通过性
- 4: Auto (自适应) - 根据路况自动调节

### TPMS信号

| 信号名 | 类型 | 范围 | 单位 | 说明 |
|-------|------|------|-----|------|
| tire_pressure_fl | Real | 0-5 | bar | 左前胎压 |
| tire_pressure_fr | Real | 0-5 | bar | 右前胎压 |

### 悬挂状态信号

| 信号名 | 类型 | 范围 | 单位 | 说明 |
|-------|------|------|-----|------|
| suspension_height_fl | Real | 150-300 | mm | 左前悬挂高度 |
| suspension_height_fr | Real | 150-300 | mm | 右前悬挂高度 |
| suspension_height_rl | Real | 150-300 | mm | 左后悬挂高度 |
| suspension_height_rr | Real | 150-300 | mm | 右后悬挂高度 |
| body_pitch | Real | -10 to 10 | deg | 车身俯仰角 |
| body_roll | Real | -10 to 10 | deg | 车身侧倾角 |
| body_pitch_rate | Real | -100 to 100 | deg/s | 俯仰角速度 |
| body_roll_rate | Real | -100 to 100 | deg/s | 侧倾角速度 |

### 轮载信号

| 信号名 | 类型 | 范围 | 单位 | 说明 |
|-------|------|------|-----|------|
| wheel_load_fl | Real | 0-5000 | N | 左前轮载 |
| wheel_load_fr | Real | 0-5000 | N | 右前轮载 |
| wheel_load_rl | Real | 0-5000 | N | 左后轮载 |
| wheel_load_rr | Real | 0-5000 | N | 右后轮载 |

---

## 输出信号说明

### 控制力输出

| 信号名 | 类型 | 范围 | 单位 | 说明 |
|-------|------|------|-----|------|
| force_fl | Real | -2000 to 2000 | N | 左前悬挂控制力 |
| force_fr | Real | -2000 to 2000 | N | 右前悬挂控制力 |
| force_rl | Real | -2000 to 2000 | N | 左后悬挂控制力 |
| force_rr | Real | -2000 to 2000 | N | 右后悬挂控制力 |

### 阻尼刚度输出

| 信号名 | 类型 | 范围 | 单位 | 说明 |
|-------|------|------|-----|------|
| damper_stiffness_fl | Real | 0-5000 | Ns/m | 左前阻尼器刚度 |
| damper_stiffness_fr | Real | 0-5000 | Ns/m | 右前阻尼器刚度 |
| damper_stiffness_rl | Real | 0-5000 | Ns/m | 左后阻尼器刚度 |
| damper_stiffness_rr | Real | 0-5000 | Ns/m | 右后阻尼器刚度 |

### 弹簧刚度输出

| 信号名 | 类型 | 范围 | 单位 | 说明 |
|-------|------|------|-----|------|
| spring_stiffness_fl | Real | 10000-50000 | N/m | 左前弹簧刚度 |
| spring_stiffness_fr | Real | 10000-50000 | N/m | 右前弹簧刚度 |
| spring_stiffness_rl | Real | 10000-50000 | N/m | 左后弹簧刚度 |
| spring_stiffness_rr | Real | 10000-50000 | N/m | 右后弹簧刚度 |

### 目标高度输出

| 信号名 | 类型 | 范围 | 单位 | 说明 |
|-------|------|------|-----|------|
| target_height_fl | Real | 150-300 | mm | 左前目标高度 |
| target_height_fr | Real | 150-300 | mm | 右前目标高度 |
| target_height_rl | Real | 150-300 | mm | 左后目标高度 |
| target_height_rr | Real | 150-300 | mm | 右后目标高度 |

### 状态输出

| 信号名 | 类型 | 范围 | 单位 | 说明 |
|-------|------|------|-----|------|
| suspension_mode_output | Real | 0-4 | - | 当前悬挂模式 |
| active_roll_bar_force | Real | -5000 to 5000 | Nm | 主动稳定杆力 |

---

## 功能特性

### 1. 高度调节

根据车速和驾驶模式自动调节车身高度：

| 车速范围 | 标准高度 | Comfort | Sport | Offroad |
|---------|---------|---------|-------|---------|
| < 60 km/h | 260 mm | 255 mm | - | 300 mm |
| 60-120 km/h | 240 mm | 235 mm | 225 mm | - |
| > 120 km/h | 220 mm | 215 mm | 205 mm | - |

### 2. 俯仰补偿

根据纵向加速度自动补偿车身俯仰：

- **制动点头（Brake Dive）**: 制动时前轮高度降低，后轮升高
- **加速抬头（Acceleration Squat）**: 加速时后轮高度降低，前轮升高

补偿公式: `pitch_compensation = longitudinal_accel × 20 (mm)`

### 3. 侧倾补偿

根据横向加速度和转向角自动补偿侧倾：

```
roll_compensation = lateral_accel × 1000 + steering_angle × 10 (Nm)
最大限制: ±5000 Nm
```

### 4. 阻尼和刚度调节

根据驾驶模式自动调节悬挂特性：

| 模式 | 弹簧刚度系数 | 阻尼刚度系数 | 特性 |
|-----|------------|------------|-----|
| Comfort | 70% | 60% | 最柔软，最大舒适性 |
| Normal | 100% | 100% | 平衡特性 |
| Sport | 130% | 140% | 最硬，最大操控性 |
| Offroad | 100% | 100% | 升高车身 |

### 5. 路面预判（"魔毯"功能）

在Auto模式下，基于ADAS路面扫描数据提前调节悬挂：

- 预判前方4m, 8m, 12m, 16m的路面状况
- 提前调节阻尼，减少冲击传递
- 实现"魔毯"般平稳的乘坐体验

### 6. 胎压补偿

当胎压低于2.0bar时：
- 弹簧刚度降低至90%
- 阻尼刚度提升至110%
- 增加行驶稳定性

---

## 使用示例

### 示例1：转弯测试

```python
from ActiveSuspension_wrapper import ActiveSuspensionPython
import numpy as np

suspension = ActiveSuspensionPython()

dt = 0.01
duration = 10.0
steps = int(duration / dt)

for i in range(steps):
    t = i * dt

    # 模拟转弯
    if 2 <= t < 4:
        steering = 45.0 * (t - 2) / 2.0
        lat_accel = 3.5 * (t - 2) / 2.0
    elif 4 <= t < 6:
        steering = 45.0
        lat_accel = 3.5
    else:
        steering = 0.0
        lat_accel = 0.0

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
        suspension_height_fl=240.0 + lat_accel * 2.0,
        suspension_height_fr=240.0 - lat_accel * 2.0,
        suspension_height_rl=240.0 + lat_accel * 1.0,
        suspension_height_rr=240.0 - lat_accel * 1.0,
        body_pitch=0.0,
        body_roll=lat_accel * 2.0,
        body_pitch_rate=0.0,
        body_roll_rate=0.0,
        wheel_load_fl=3000.0,
        wheel_load_fr=3000.0,
        wheel_load_rl=3000.0,
        wheel_load_rr=3000.0,
        dt=dt
    )

    print(f"t={t:.2f}s: 侧倾补偿力={output.active_roll_bar_force:.0f}Nm")
```

### 示例2：制动测试

```python
from ActiveSuspension_wrapper import ActiveSuspensionPython

suspension = ActiveSuspensionPython()

# 模拟制动
output = suspension.step(
    brake_pressure=100.0,  # 强制动
    yaw_rate=0.0,
    lateral_accel=0.0,
    longitudinal_accel=-8.0,  # 强减速
    steering_angle=0.0,
    steering_rate=0.0,
    vehicle_speed=80.0,
    accelerator_pedal=0.0,
    motor_torque=0.0,
    road_preview=[0.0, 0.0, 0.0, 0.0],
    driving_mode=1.0,
    tire_pressure_fl=2.3,
    tire_pressure_fr=2.3,
    suspension_height_fl=235.0,  # 前轮降低
    suspension_height_fr=235.0,
    suspension_height_rl=245.0,  # 后轮升高
    suspension_height_rr=245.0,
    body_pitch=-4.0,  # 车身前倾
    body_roll=0.0,
    body_pitch_rate=0.0,
    body_roll_rate=0.0,
    wheel_load_fl=3500.0,  # 前轮载荷增加
    wheel_load_fr=3500.0,
    wheel_load_rl=2500.0,  # 后轮载荷减少
    wheel_load_rr=2500.0,
    dt=0.01
)

print(f"俯仰补偿: 前轮控制力={output.force_fl:.0f}N, "
      f"后轮控制力={output.force_rl:.0f}N")
```

### 示例3：驾驶模式切换

```python
from ActiveSuspension_wrapper import ActiveSuspensionPython

suspension = ActiveSuspensionPython()

# Comfort模式
output_comfort = suspension.step(
    # ... (其他输入)
    driving_mode=0.0,
    # ...
    dt=0.01
)

print(f"Comfort模式: 弹簧刚度={output_comfort.spring_stiffness_fl:.0f}N/m, "
      f"阻尼刚度={output_comfort.damper_stiffness_fl:.0f}Ns/m")

# Sport模式
output_sport = suspension.step(
    # ... (其他输入)
    driving_mode=2.0,
    # ...
    dt=0.01
)

print(f"Sport模式: 弹簧刚度={output_sport.spring_stiffness_fl:.0f}N/m, "
      f"阻尼刚度={output_sport.damper_stiffness_fl:.0f}Ns/m")
```

---

## 测试场景

项目包含5个完整的测试场景：

1. **制动点头测试** (`test_brake_dive.png`)
   - 模拟强制动场景
   - 观察俯仰补偿和前后控制力

2. **加速抬头测试** (`test_acceleration_squat.png`)
   - 模拟加速场景
   - 观察后悬挂控制

3. **驾驶模式测试**
   - 测试Comfort/Normal/Sport/Offroad模式
   - 对比不同模式的刚度和阻尼

4. **路面预判测试** (`test_road_preview.png`)
   - 模拟路面颠簸
   - 观察路面预判控制效果

5. **车速自适应测试**
   - 测试不同车速下的目标高度
   - 验证高度自动调节

运行测试：
```bash
cd tests
python test_scenarios.py
```

---

## 参数调整

模型参数可以在Python包装器中调整：

```python
from ActiveSuspension_wrapper import ActiveSuspensionPython

suspension = ActiveSuspensionPython()

# 调整参数
suspension.mass_body = 1500.0  # 车身质量
suspension.spring_stiffness_nominal = 30000.0  # 名义弹簧刚度
suspension.damper_stiffness_nominal = 3000.0  # 名义阻尼刚度
suspension.max_suspension_force = 2000.0  # 最大控制力
suspension.max_roll_bar_force = 5000.0  # 最大稳定杆力
```

---

## 性能指标

- **控制周期**: 10ms (100Hz)
- **响应时间**: <20ms
- **控制力范围**: ±2000N
- **稳定杆力范围**: ±5000Nm
- **高度调节范围**: 150-300mm
- **阻尼调节范围**: 60%-140%
- **计算延迟**: <1ms

---

## 常见问题

### Q1: 如何选择使用Python包装器还是FMU？

**A:**
- **Python包装器**: 适合快速原型、算法验证、Python系统集成
- **FMU**: 适合联合仿真、商业平台集成、标准交付

### Q2: 如何修改控制算法？

**A:** 在Python包装器中修改以下方法：
- `_calculate_suspension_force()` - 控制力计算
- `_calculate_adjustment()` - 刚度阻尼调节
- `_calculate_road_compensation()` - 路面补偿

### Q3: 如何添加新的输入信号？

**A:**
1. 在`SuspensionState`中添加新字段
2. 在`step()`方法中添加新参数
3. 在控制算法中使用新信号

### Q4: 如何生成标准FMU？

**A:**
1. 安装OpenModelica: https://openmodelica.org/
2. 运行: `python src/fmu_generator.py`
3. 生成的FMU在`fmu/ActiveSuspension.fmu`

### Q5: 如何集成到车辆仿真？

**A:** 提供两种集成方式：

**Python集成:**
```python
from ActiveSuspension_wrapper import ActiveSuspensionPython

suspension = ActiveSuspensionPython()

# 在仿真循环中
for t in time:
    # 获取车辆状态
    vehicle_state = get_vehicle_state()

    # 计算悬挂输出
    output = suspension.step(
        # 输入信号
        brake_pressure=vehicle_state.brake_pressure,
        # ...
        dt=dt
    )

    # 应用悬挂控制
    apply_suspension_control(output)
```

**FMU集成:**
```python
import fmpy

# 加载FMU
fmu = fmpy.load('ActiveSuspension.fmu')

# 在仿真循环中
for t in time:
    # 设置输入
    fmu.set_real([...], [...])

    # 执行一步
    fmu.do_step(t, dt)

    # 获取输出
    outputs = fmu.get_real([...])
```

---

## 技术支持

- **GitHub**: https://github.com/zhang57zhang/vehicle_dbc
- **文档**: `docs/` 目录
- **示例**: `tests/` 和 `fmu/` 目录
- **Modelica文件**: `models/ActiveSuspension.mo`

---

## 版本历史

### v1.0.0 (2026-02-28)
- ✅ 完整的主动悬架模型
- ✅ Python包装器
- ✅ 5个测试场景
- ✅ 详细文档

---

**祝您使用愉快！**
