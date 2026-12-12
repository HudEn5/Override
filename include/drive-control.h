#pragma once

#include <cmath>

namespace drive {
enum class motion_state { idle, running, done, cancelled, error };
struct point_config {
  double position_tolerance_mm = 5;
  double pose_stale_ms = 200;
  unsigned max_heading_realignments = 2;  // 转后中心位移时，直行前最多重新对准两次；0用于旧行为对照。
  double turn_finish_speed_scale = 1.5;   // 放大点位补角下限；仍按角度窗口缩放，兼顾远点精度。
};

// 默认静默；长按只切换一次，启动或重连时按住按钮也不会自动开始回传。
class telemetry_switch {
 public:
  bool Update(bool pressed, bool connected) {
    if (!connected)
      active = false;
    else if (previous_connected && pressed && !previous_pressed)
      active = !active;
    previous_pressed = pressed;
    previous_connected = connected;
    return active;
  }

 private:
  bool active = false;
  bool previous_pressed = false;
  bool previous_connected = false;
};

struct motor_feedback {
  bool online = false;
  double rpm = 0.0;
  double millivolts = 0.0;
  double position_deg = 0.0;
  bool position_valid = false;
  double current_A = 0.0;
  bool diagnostic_valid = false;  // 仅给需要交叉验证的 LF、LM 读取角度和电流。
};

struct feedback {
  motor_feedback left[4];
  motor_feedback right[4];
};

// 每一位对应本侧一台电机；位移异常与 SDK 转速异常分开记录。
struct encoder_quality {
  unsigned position_pair_mask = 0;  // 前后两帧都能读到位置。
  unsigned jump_mask = 0;           // 该电机差分转速非有限或超过量程。
  double raw_rpm[4] = {};          // 未滤波的编码器差分转速，需结合位置掩码与采样间隔读取。
};
struct side_sample {
  encoder_quality encoder;
  bool velocity_valid = false;
  unsigned int online_mask = 0;
  double raw_rpm[4] = {};
  double raw_average_rpm = 0.0;
  double rpm = 0.0;
  double acceleration = 0.0;  // rpm/s
  double millivolts = 0.0;    // 四台电机实测电压的平均值
  bool acceleration_valid = false;
  unsigned int rejected_rpm_mask = 0;  // 原始 SDK 转速超量程/无效，原值仍用于诊断。
  bool encoder_velocity_valid = false;
  double encoder_rpm = 0.0;  // 四台位置差分的平均转速，20 ms 低通。
};

class velocity_sampler {
 public:
  side_sample Update(const motor_feedback (&motors)[4], double time_ms) {
    side_sample result;
    const double dt = (time_ms - previous_time) / 1000.0;
    const bool interval_valid = std::isfinite(time_ms) && time_ms >= 0 && dt > 0 && dt <= 0.2;
    unsigned position_mask = 0;
    auto& encoder_raw = result.encoder.raw_rpm;
    for (int i = 0; i < 4; ++i) {
      const unsigned bit = 1u << i;
      if (motors[i].online && motors[i].position_valid && std::isfinite(motors[i].position_deg))
        position_mask |= bit;
      if (interval_valid && (position_mask & previous_position_mask & bit)) {
        encoder_raw[i] = (motors[i].position_deg - previous_positions[i]) / (6.0 * dt);
        if (!std::isfinite(encoder_raw[i]) || std::fabs(encoder_raw[i]) > RPM_LIMIT)
          result.encoder.jump_mask |= bit;
      }
    }
    result.encoder.position_pair_mask = previous_position_mask & position_mask;
    const bool encoder_valid = interval_valid && result.encoder.position_pair_mask == 15 && !result.encoder.jump_mask;
    previous_position_mask = std::isfinite(time_ms) && time_ms >= 0 ? position_mask : 0;
    for (int i = 0; i < 4; ++i)
      previous_positions[i] = motors[i].position_deg;
    if (encoder_valid) {
      double mean = 0;
      for (int i = 0; i < 4; ++i)
        mean += encoder_raw[i] / 4.0;
      if (!encoder_initialized)
        encoder_filtered_rpm = mean;
      else
        encoder_filtered_rpm += dt / (0.02 + dt) * (mean - encoder_filtered_rpm);
      encoder_initialized = true;
      result.encoder_velocity_valid = true;
      result.encoder_rpm = encoder_filtered_rpm;
    } else
      encoder_initialized = false;
    double cleaned_average = 0;
    bool cleaned_valid = true;
    for (int i = 0; i < 4; ++i) {
      if (motors[i].online && std::isfinite(motors[i].rpm) && std::isfinite(motors[i].millivolts)) {
        result.online_mask |= 1u << i;
        result.raw_rpm[i] = motors[i].rpm;
        result.raw_average_rpm += motors[i].rpm / 4.0;
        result.millivolts += motors[i].millivolts / 4.0;
      }
      double rpm = motors[i].rpm;
      if (!std::isfinite(rpm) || std::fabs(rpm) > RPM_LIMIT) {
        result.rejected_rpm_mask |= 1u << i;
        // 只用真实位置变化替代异常值，不把它夹成 600 rpm，也不拿其他电机凑平均。
        if (encoder_valid)
          rpm = encoder_raw[i];
        else
          cleaned_valid = false;
      }
      if (std::isfinite(rpm))
        cleaned_average += rpm / 4.0;
    }
    // 整侧有效才计算平均速度，掉线时不把剩余电机误当成四台平均值。
    if (result.online_mask != 15 || !cleaned_valid || !std::isfinite(time_ms) || time_ms < 0) {
      initialized = false;
      previous_time = time_ms;
      result.raw_average_rpm = result.millivolts = 0.0;
      return result;
    }
    if (!initialized || dt <= 0 || dt > 0.2) {
      filtered_rpm = cleaned_average;
    } else {
      // 按实际 dt 滤波和求加速度。首样本、重连或长间隔后的加速度无效。
      const double previous_rpm = filtered_rpm;
      filtered_rpm += dt / (0.04 + dt) * (cleaned_average - filtered_rpm);
      result.acceleration = (filtered_rpm - previous_rpm) / dt;
      result.acceleration_valid = true;
    }
    previous_time = time_ms;
    initialized = true;
    result.velocity_valid = true;
    result.rpm = filtered_rpm;
    return result;
  }

 private:
  static constexpr double RPM_LIMIT = 720.0;  // 当前 600 rpm 底盘保留 20% 余量。
  bool initialized = false;
  double previous_time = 0.0;
  double filtered_rpm = 0.0;
  unsigned previous_position_mask = 0;
  bool encoder_initialized = false;
  double previous_positions[4] = {};
  double encoder_filtered_rpm = 0;
};

struct feedforward_config {
  // 用实测数据辨识后填写。kA 为 0 时仅包含静态和速度项。
  double kS = 0.0;  // mV
  double kV = 0.0;  // mV/rpm
  double kA = 0.0;  // mV/(rpm/s)
  double max_voltage = 12000.0;
  bool calibrated = false;
};

struct feedforward_output {
  bool valid = false;
  bool saturated = false;
  double requested_mV = 0.0;
  double millivolts = 0.0;
};

class motor_feedforward {
 public:
  explicit motor_feedforward(const feedforward_config& parameters) : settings(parameters) {}

  feedforward_output Calculate(double velocity_rpm, double acceleration_rpm_s) const {
    feedforward_output result;
    if (!settings.calibrated || !std::isfinite(settings.kS) || settings.kS < 0 ||
        !std::isfinite(settings.kV) || settings.kV <= 0 || !std::isfinite(settings.kA) || settings.kA < 0 ||
        !std::isfinite(settings.max_voltage) || settings.max_voltage <= 0 || settings.max_voltage > 12000 ||
        !std::isfinite(velocity_rpm) || !std::isfinite(acceleration_rpm_s))
      return result;
    // 起步瞬间速度为零时按目标加速度判断静摩擦方向，静止目标输出为零。
    const double direction_input = std::fabs(velocity_rpm) > 1e-6 ? velocity_rpm : acceleration_rpm_s;
    const double direction = direction_input > 1e-6 ? 1.0 : (direction_input < -1e-6 ? -1.0 : 0.0);
    result.requested_mV =
        settings.kS * direction + settings.kV * velocity_rpm + settings.kA * acceleration_rpm_s;
    if (!std::isfinite(result.requested_mV))
      return feedforward_output();
    result.millivolts = result.requested_mV;
    if (result.millivolts > settings.max_voltage)
      result.millivolts = settings.max_voltage;
    if (result.millivolts < -settings.max_voltage)
      result.millivolts = -settings.max_voltage;
    result.saturated = result.millivolts != result.requested_mV;
    result.valid = true;
    return result;
  }

 private:
  feedforward_config settings;
};
// 位姿以底盘中心为原点：mm，X为初始前方，Y为初始左方，逆时针为正。
struct pose {
  double x_mm = 0, y_mm = 0, heading_deg = 0, time_ms = 0;
  bool valid = false, needs_reset = false;
};

// 只由主循环写，读者使用已有runtime_info快照；实现集中在src/odometry.cpp。
class odometry {
 public:
  bool Configure(double wheel_diameter_mm, double motor_revs_per_wheel_rev, double track_width_mm);
  bool SetPose(double x_mm, double y_mm, double heading_deg);
  void Update(double left_deg, double right_deg, double imu_deg, double now_ms, bool ready);
  const pose& Info() const {
    return value;
  }

 private:
  void Lose();
  pose value;
  bool configured = false, seeded = false;
  double mm_per_degree = 0, max_heading_rate = 0;
  double previous_left = 0, previous_right = 0, previous_imu = 0;
};
}  // 底盘控制命名空间
