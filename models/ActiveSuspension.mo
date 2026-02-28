within Vehicle_Suspension;

model ActiveSuspension
  "主动悬架系统仿真模型"
  "基于1/4车辆模型的主动悬架，包含CDC控制、高度调节、防侧倾功能"

  // ========== 外部输入接口 ==========
  // 来自ESP
  input Real brake_pressure "制动压力 (bar)";
  input Real yaw_rate "偏航角速度 (deg/s)";
  input Real lateral_accel "横向加速度 (m/s^2)";
  input Real longitudinal_accel "纵向加速度 (m/s^2)";

  // 来自EPS
  input Real steering_angle "方向盘转角 (deg)";
  input Real steering_rate "转向角速度 (deg/s)";

  // 来自VCU
  input Real vehicle_speed "车速 (km/h)";
  input Real accelerator_pedal "加速踏板位置 (%)";
  input Real motor_torque "电机扭矩 (Nm)";

  // 来自ADAS
  input Real road_preview[4] "路面预判数据 (前方4m,8m,12m,16m的路面高度mm)";
  input Real driving_mode "驾驶模式: 0=Comfort, 1=Normal, 2=Sport, 3=Offroad, 4=Auto";

  // 来自TPMS
  input Real tire_pressure_fl "左前胎压 (bar)";
  input Real tire_pressure_fr "右前胎压 (bar)";

  // ========== 自身状态接口 ==========
  input Real suspension_height_fl "左前悬挂高度 (mm)";
  input Real suspension_height_fr "右前悬挂高度 (mm)";
  input Real suspension_height_rl "左后悬挂高度 (mm)";
  input Real suspension_height_rr "右后悬挂高度 (mm)";

  input Real body_pitch "车身俯仰角 (deg)";
  input Real body_roll "车身侧倾角 (deg)";
  input Real body_pitch_rate "俯仰角速度 (deg/s)";
  input Real body_roll_rate "侧倾角速度 (deg/s)";

  input Real wheel_load_fl "左前轮载 (N)";
  input Real wheel_load_fr "右前轮载 (N)";
  input Real wheel_load_rl "左后轮载 (N)";
  input Real wheel_load_rr "右后轮载 (N)";

  // ========== 控制输出接口 ==========
  output Real suspension_force_fl "左前悬挂控制力 (N)";
  output Real suspension_force_fr "右前悬挂控制力 (N)";
  output Real suspension_force_rl "左后悬挂控制力 (N)";
  output Real suspension_force_rr "右后悬挂控制力 (N)";

  output Real damper_stiffness_fl "左前阻尼器刚度 (Ns/m)";
  output Real damper_stiffness_fr "右前阻尼器刚度 (Ns/m)";
  output Real damper_stiffness_rl "左后阻尼器刚度 (Ns/m)";
  output Real damper_stiffness_rr "右后阻尼器刚度 (Ns/m)";

  output Real spring_stiffness_fl "左前弹簧刚度 (N/m)";
  output Real spring_stiffness_fr "右前弹簧刚度 (N/m)";
  output Real spring_stiffness_rl "左后弹簧刚度 (N/m)";
  output Real spring_stiffness_rr "右后弹簧刚度 (N/m)";

  output Real target_height_fl "左前目标高度 (mm)";
  output Real target_height_fr "右前目标高度 (mm)";
  output Real target_height_rl "左后目标高度 (mm)";
  output Real target_height_rr "右后目标高度 (mm)";

  output Real suspension_mode_output "当前悬挂模式";
  output Real active_roll_bar_force "主动稳定杆力 (Nm)";

  // ========== 参数定义 ==========
  parameter Real mass_body = 1500 "车身质量 (kg)";
  parameter Real mass_unsprung = 50 "簧下质量 (kg)";
  parameter Real wheel_base = 2.7 "轴距 (m)";
  parameter Real track_width = 1.6 "轮距 (m)";

  parameter Real spring_stiffness_nominal = 30000 "名义弹簧刚度 (N/m)";
  parameter Real damper_stiffness_nominal = 3000 "名义阻尼刚度 (Ns/m)";

  parameter Real max_suspension_force = 2000 "最大悬挂控制力 (N)";
  parameter Real max_roll_bar_force = 5000 "最大稳定杆力 (Nm)";

  parameter Real height_min = 150 "最小悬挂高度 (mm)";
  parameter Real height_max = 300 "最大悬挂高度 (mm)";

  // ========== 内部变量 ==========
  Real target_body_height[4] "目标车身高度 (mm)";
  Real height_error[4] "高度误差 (mm)";
  Real roll_compensation "侧倾补偿力";
  Real pitch_compensation "俯仰补偿力";
  Real damping_adjustment[4] "阻尼调节系数";
  Real stiffness_adjustment[4] "刚度调节系数";
  Real road_compensation[4] "路面补偿力";

  Real lateral_accel_filtered "滤波后的横向加速度";
  Real longitudinal_accel_filtered "滤波后的纵向加速度";

protected
  // 一阶低通滤波器
  parameter Real filter_tau = 0.1 "滤波时间常数 (s)";
  Real filter_state_accel_lat;
  Real filter_state_accel_long;

initial algorithm
  // 初始化滤波器状态
  lateral_accel_filtered := 0;
  longitudinal_accel_filtered := 0;

equation
  // ========== 1. 信号滤波 ==========
  der(filter_state_accel_lat) = (lateral_accel - lateral_accel_filtered) / filter_tau;
  lateral_accel_filtered = filter_state_accel_lat;

  der(filter_state_accel_long) = (longitudinal_accel - longitudinal_accel_filtered) / filter_tau;
  longitudinal_accel_filtered = filter_state_accel_long;

  // ========== 2. 目标高度计算 ==========
  // 根据车速和驾驶模式调整目标高度
  if vehicle_speed < 60 then
    // 低速：升高车身，提升通过性
    target_body_height[1] = 260;  // FL
    target_body_height[2] = 260;  // FR
    target_body_height[3] = 260;  // RL
    target_body_height[4] = 260;  // RR
  elseif vehicle_speed < 120 then
    // 中速：标准高度
    target_body_height[1] = 240;  // FL
    target_body_height[2] = 240;  // FR
    target_body_height[3] = 240;  // RL
    target_body_height[4] = 240;  // RR
  else
    // 高速：降低车身，减少风阻
    target_body_height[1] = 220;  // FL
    target_body_height[2] = 220;  // FR
    target_body_height[3] = 220;  // RL
    target_body_height[4] = 220;  // RR
  end if;

  // 驾驶模式调节
  if driving_mode == 0 then  // Comfort
    // 高度略微降低，提升稳定性
    target_body_height = target_body_height - 5;
  elseif driving_mode == 2 then  // Sport
    // 降低高度，提升操控
    target_body_height = target_body_height - 15;
  elseif driving_mode == 3 then  // Offroad
    // 升高车身，提升通过性
    target_body_height = target_body_height + 40;
  end if;

  // 俯仰补偿（制动点头/加速抬头）
  pitch_compensation = longitudinal_accel_filtered * 20;  // 俯仰补偿系数
  target_body_height[1] = target_body_height[1] - pitch_compensation;  // 前轮
  target_body_height[2] = target_body_height[2] - pitch_compensation;
  target_body_height[3] = target_body_height[3] + pitch_compensation;  // 后轮
  target_body_height[4] = target_body_height[4] + pitch_compensation;

  // ========== 3. 高度控制 ==========
  height_error[1] = target_body_height[1] - suspension_height_fl;
  height_error[2] = target_body_height[2] - suspension_height_fr;
  height_error[3] = target_body_height[3] - suspension_height_rl;
  height_error[4] = target_body_height[4] - suspension_height_rr;

  // 目标高度输出
  target_height_fl = target_body_height[1];
  target_height_fr = target_body_height[2];
  target_height_rl = target_body_height[3];
  target_height_rr = target_body_height[4];

  // ========== 4. 侧倾补偿 ==========
  // 根据横向加速度和转向角计算侧倾补偿
  roll_compensation = lateral_accel_filtered * 1000 + steering_angle * 10;

  // 限制最大侧倾补偿
  roll_compensation = smooth(0, max_roll_bar_force, roll_compensation);

  // 主动稳定杆力输出
  active_roll_bar_force = roll_compensation;

  // ========== 5. 阻尼和刚度调节 ==========
  // 根据驾驶模式和路面状况调节
  if driving_mode == 0 then  // Comfort
    stiffness_adjustment = {0.7, 0.7, 0.7, 0.7};
    damping_adjustment = {0.6, 0.6, 0.6, 0.6};
  elseif driving_mode == 1 then  // Normal
    stiffness_adjustment = {1.0, 1.0, 1.0, 1.0};
    damping_adjustment = {1.0, 1.0, 1.0, 1.0};
  elseif driving_mode == 2 then  // Sport
    stiffness_adjustment = {1.3, 1.3, 1.3, 1.3};
    damping_adjustment = {1.4, 1.4, 1.4, 1.4};
  else  // Auto/Offroad
    stiffness_adjustment = {1.0, 1.0, 1.0, 1.0};
    damping_adjustment = {1.0, 1.0, 1.0, 1.0};
  end if;

  // 轮胎压力补偿
  if tire_pressure_fl < 2.0 then
    stiffness_adjustment[1] = stiffness_adjustment[1] * 0.9;  // 降低刚度
    damping_adjustment[1] = damping_adjustment[1] * 1.1;      // 增加阻尼
  end if;
  if tire_pressure_fr < 2.0 then
    stiffness_adjustment[2] = stiffness_adjustment[2] * 0.9;
    damping_adjustment[2] = damping_adjustment[2] * 1.1;
  end if;

  // 输出弹簧和阻尼刚度
  spring_stiffness_fl = spring_stiffness_nominal * stiffness_adjustment[1];
  spring_stiffness_fr = spring_stiffness_nominal * stiffness_adjustment[2];
  spring_stiffness_rl = spring_stiffness_nominal * stiffness_adjustment[3];
  spring_stiffness_rr = spring_stiffness_nominal * stiffness_adjustment[4];

  damper_stiffness_fl = damper_stiffness_nominal * damping_adjustment[1];
  damper_stiffness_fr = damper_stiffness_nominal * damping_adjustment[2];
  damper_stiffness_rl = damper_stiffness_nominal * damping_adjustment[3];
  damper_stiffness_rr = damper_stiffness_nominal * damping_adjustment[4];

  // ========== 6. 路面预判补偿 ==========
  // 基于路面预判数据提前调节悬挂
  for i in 1:4 loop
    road_compensation[i] = 0;
    if driving_mode == 4 then  // Auto模式启用路面预判
      // 根据路面高度差计算补偿
      for j in 1:4 loop
        road_compensation[i] = road_compensation[i] + road_preview[j] * (10 - j * 2);
      end for;
    end if;
    // 限制最大补偿力
    road_compensation[i] = smooth(-500, 500, road_compensation[i]);
  end for;

  // ========== 7. 悬挂控制力计算 ==========
  // PID控制 + 高度补偿 + 侧倾补偿 + 路面补偿
  suspension_force_fl = height_error[1] * 500 + body_pitch_rate * 50 + roll_compensation * 0.25 + road_compensation[1];
  suspension_force_fr = height_error[2] * 500 + body_pitch_rate * 50 - roll_compensation * 0.25 + road_compensation[2];
  suspension_force_rl = height_error[3] * 500 - body_pitch_rate * 50 + roll_compensation * 0.25 + road_compensation[3];
  suspension_force_rr = height_error[4] * 500 - body_pitch_rate * 50 - roll_compensation * 0.25 + road_compensation[4];

  // 限制最大控制力
  suspension_force_fl = smooth(-max_suspension_force, max_suspension_force, suspension_force_fl);
  suspension_force_fr = smooth(-max_suspension_force, max_suspension_force, suspension_force_fr);
  suspension_force_rl = smooth(-max_suspension_force, max_suspension_force, suspension_force_rl);
  suspension_force_rr = smooth(-max_suspension_force, max_suspension_force, suspension_force_rr);

  // ========== 8. 悬挂模式输出 ==========
  suspension_mode_output = driving_mode;

  // 辅助函数：限制范围
  function smooth
    input Real min_val;
    input Real max_val;
    input Real x;
    output Real y;
  algorithm
    if x < min_val then
      y := min_val;
    elseif x > max_val then
      y := max_val;
    else
      y := x;
    end if;
  end smooth;

end ActiveSuspension;
