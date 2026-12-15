#pragma once

#include <algorithm>
#include <cmath>
#include "mechanism-control.h"

// 手臂与夹爪在这里计算输出，电机由 main 统一写入。
namespace mechanisms {
enum class state { idle, running, done, cancelled, error };
struct feedback {
  bool arm_online = false, arm_valid = false, claw_online = false;
  double left_deg = 0, right_deg = 0;
  double left_deg_s = 0, right_deg_s = 0;
};
struct lift_info {
  state result = state::idle;
  const char* status = "NO ZERO";
  const char* command_status = "READY";
  const char* sensor_fault = nullptr;  // 锁存异常当拍的输入，避免回传时只看到上一帧有效角度。
  double fault_left_deg_s = 0, fault_right_deg_s = 0;
  bool homed = false;
  bool feedback_valid = false;  // 仅当本拍实际刷新了两侧编码器时纳入采样。
  double left_deg = 0, right_deg = 0, target_deg = 0;
  double elapsed_ms = 0;
  double reference_deg_s = 0, measured_deg_s = 0;
  double control_dt_ms = 0, requested_height_mm = 0;
  bool height_requested = false, height_mapped = false;
  int left_mV = 0, right_mV = 0;
  double position_deg() const {
    return 0.5 * left_deg + 0.5 * right_deg;
  }
};

struct claw_info {
  state result = state::idle;
  const char* status = "READY";
  double duration_ms = 0, elapsed_ms = 0;
  int millivolts = 0;  // 正值闭合或夹持，负值张开。
};

struct arm_tuning_info {
  bool visible = false;
  unsigned run = 0;
  int up_mV = 4000, down_mV = 2500;
  double time_ms = 0, elapsed_ms = 0, left_deg_s = 0, right_deg_s = 0;
  const char* status = "READY";
};

// R1/R2 点动测定电压响应。松键、超时和行程限制都撤压并等待按键释放。
class arm_tuning_test {
 public:
  arm_tuning_test(int minimum_up, int maximum_up, int down, double maximum_deg, double pulse_ms)
      : minimum_up_mV(minimum_up), maximum_up_mV(maximum_up), upper_deg(maximum_deg), duration_ms(pulse_ms) {
    info.up_mV = minimum_up;
    info.down_mV = down;
  }
  const arm_tuning_info& Update(bool enabled, const manual::input& input, const feedback& frame,
                                const lift_info& lift, double now, manual::output& output) {
    info.visible = enabled;
    if (!enabled) {
      direction = 0;
      released = false;
      info.status = "READY";
      return info;
    }
    output.arm_enabled = true;
    output.arm_mV = 0;
    output.arm_stop = manual::stopping::hold;
    info.time_ms = now;
    info.left_deg_s = frame.left_deg_s;
    info.right_deg_s = frame.right_deg_s;
    const int requested = static_cast<int>(input.arm_up) - static_cast<int>(input.arm_down);
    const int step = static_cast<int>(input.test_next && !last_up) -
                     static_cast<int>(input.test_previous && !last_down);
    last_up = input.test_next;
    last_down = input.test_previous;
    if (input.test_cancel || !frame.arm_online || !frame.arm_valid || !lift.homed) {
      released = false;
      return Stop(input.test_cancel ? "STOP" : "ARM NOT READY");
    }
    if (direction == 0) {
      if (!input.arm_up && !input.arm_down) {
        released = true;
        info.up_mV = std::max(minimum_up_mV, std::min(maximum_up_mV, info.up_mV + 1000 * step));
        return info;
      }
      if (requested == 0 || !released)
        return info;
      direction = requested;
      released = false;
      started_ms = now;
      ++info.run;
    }
    info.elapsed_ms = now - started_ms;
    if (requested != direction)
      return Stop("RELEASE");
    if (!std::isfinite(info.elapsed_ms) || info.elapsed_ms < 0 || info.elapsed_ms >= duration_ms)
      return Stop("PULSE END");
    if ((direction > 0 && std::max(lift.left_deg, lift.right_deg) >= upper_deg) ||
        (direction < 0 && std::min(lift.left_deg, lift.right_deg) <= 0.0))
      return Stop("ANGLE LIMIT");
    if (std::fabs(lift.left_deg - lift.right_deg) > 12)
      return Stop("ARM MISMATCH");
    output.arm_mV = direction > 0 ? info.up_mV : -info.down_mV;
    info.status = "RUN";
    return info;
  }

 private:
  const arm_tuning_info& Stop(const char* status) {
    direction = 0;
    info.status = status;
    return info;
  }
  arm_tuning_info info;
  const int minimum_up_mV, maximum_up_mV;
  const double upper_deg, duration_ms;
  double started_ms = 0;
  int direction = 0;
  bool released = false, last_up = false, last_down = false;
};

// 自动路线使用的具名动作编号；角度相对于启动时的机械起点，不是关节角或毫米。
namespace preset {
constexpr int lift_start = 0, lift_raised = 1;
constexpr int claw_open = 0, claw_close = 1;
}
constexpr double LIFT_START_DEG = 0;
constexpr double LIFT_RAISED_DEG = 240;
constexpr double CLAW_OPEN_MS = 200, CLAW_CLOSE_MS = 200;

struct height_point {
  double height_mm = 0, motor_deg = 0;
};
struct height_calibration {
  // 未测量时保持 0；实测同一最低零点的三组“升高毫米、屏幕平均角度”后填入。
  int point_count = 0;
  height_point points[3];
};
struct lift_config {
  // 两台电机共轴，所有角度均为相对零点的电机输出轴角度。
  double minimum_deg = 0, maximum_deg = 600;
  int up_mV = 12000;  // 定电压抬升，主程序沿用手控上升电压。
  // 上浮容差只用于停稳验收。抬升仍按原来的 5° 上边界提前撤压。
  double up_capture_offset_deg = 2, up_tolerance_deg = 8, up_capture_lead_ms = 50;
  // 下降闭环保留原来的电压与过冲修正。
  int up_cruise_mV = 5000, up_approach_mV = 5000;
  int up_stall_assist_mV = 1000;  // 下降过冲后向上修正的补力。
  int down_cruise_mV = 1400, down_approach_mV = 650;
  int maximum_up_mV = 6000, maximum_down_mV = 2500;
  double max_up_deg_s = 80, max_down_deg_s = 60;
  double approach_deg = 18, velocity_kP = 29, rate_filter_ms = 35;
  // 放料时持续下压，两个编码器在确认时间内都没有明显位移才算受阻。
  double contact_confirm_ms = 120, contact_motion_deg = 0.6;
  double limit_margin_deg = 2;  // 行程两端的位置保护余量，独立于正常到位容差。
  double tolerance_deg = 2, stopped_deg_s = 8, settle_ms = 200;
  double down_to_height_settle_ms = 120;  // 降到非零放料高度时的稳定确认时间。
  // 进内层窗口后由电机 hold 接管，留时间吸收皮筋回弹。
  double hold_capture_deg = 1, hold_recheck_ms = 240;
  double hold_drift_deg = 1;  // 停稳窗口内每侧编码器允许的位移。
  double maximum_gap_ms = 100;
  double sensor_grace_ms = 100;  // 升降中读数异常时先保持，允许短暂恢复。
  double assist_delay_ms = 120, assist_ramp_ms = 100, assist_progress_deg = 1;
  int assist_minimum_mV = 1500;
  height_calibration height;
};
struct claw_config {
  int voltage_mV = 6000;
  int hold_mV = 0;
  double maximum_duration_ms = 5000, maximum_gap_ms = 100;
};
class lift_controller {
 public:
  void configure(const lift_config& value) {
    config = value;
    cancel();
  }
  const lift_info& info() const {
    return value;
  }
  bool at_target() const {
    return value.result == state::done;
  }
  bool busy() const {
    return value.result == state::running;
  }
  void notice(const char* reason) {
    value.command_status = reason;
  }

  void observe(const feedback& frame, bool permitted, double time_ms) {
    data = frame;
    value.feedback_valid = false;
    allowed = permitted;
    const double gap = have_frame ? time_ms - now : 0;
    value.control_dt_ms = gap;
    clock_valid =
        std::isfinite(time_ms) && time_ms >= 0 && (!have_frame || (gap >= 0 && gap <= config.maximum_gap_ms));
    now = time_ms;
    have_frame = true;
    if (!clock_valid || !data.arm_online) {
      if (value.homed || busy())
        fail(!clock_valid ? "CLOCK/STALE" : "MOTOR OFF");
      value.homed = false;
      return;
    }
    if (const char* fault = feedback_fault()) {
      if (!allowed)
        cancel();
      else if (busy()) {
        record_sensor_fault(fault);
        pause_for_sensor();
      } else if (hold_zero && at_target()) {
        value.left_mV = value.right_mV = 0;
        if (sensor_bad_since < 0)
          sensor_bad_since = now;
        if (now - sensor_bad_since >= config.sensor_grace_ms)
          fail("ARM SENSOR");
      }
      return;
    }
    if (sensor_bad_since >= 0 && busy()) {
      value.measured_deg_s = 0.5 * data.left_deg_s + 0.5 * data.right_deg_s;
      value.sensor_fault = nullptr;
    }
    sensor_bad_since = -1;
    value.left_deg = data.left_deg - zero_left;
    value.right_deg = data.right_deg - zero_right;
    value.feedback_valid = true;
    if (!allowed) {
      preload_recovery = false;
      cancel();
      return;
    }
    if (busy())
      update();
    else if (preload_recovery && at_target() && std::min(value.left_deg, value.right_deg) < preload_limit())
      fail("POSITION LIMIT");
    else if (hold_zero && at_target())
      maintain_zero();
  }

  // startup=true 仅由主循环在上电首次有效反馈时调用；当前位置作为相对零点，不找机械限位。
  bool zero_here(bool startup = false) {
    if (busy())
      return false;
    if (!have_frame || !clock_valid || feedback_fault() || !valid_config() ||
        (!startup && (!allowed || !stopped())))
      return false;
    zero_left = data.left_deg;
    zero_right = data.right_deg;
    value = lift_info();
    value.homed = true;
    value.status = "ZEROED";
    return true;
  }

  // 绝对目标相对于本次 zero_here 的参考；忙时拒绝覆盖，显式 cancel 后才能换目标。
  bool LiftTo(double target_deg, double timeout_ms, bool finish_on_contact = false, bool keep_low = false,
              int down_preload_mV = 0) {
    if (busy())
      return false;
    value.height_requested = value.height_mapped = false;
    if (!valid_config())
      return fail("CONFIG");
    if (!std::isfinite(timeout_ms) || timeout_ms <= 0)
      return fail("TIMEOUT CONFIG");
    if (!allowed)
      return fail("DISABLED");
    value.sensor_fault = nullptr;
    const char* fault = feedback_fault();
    if (fault) {
      record_sensor_fault(fault);
      // 已归零且位置可读时，允许启动瞬间的测速异常沿用运行中的恢复窗口。
      if (!value.homed || !clock_valid || !data.arm_online || !std::isfinite(data.left_deg) ||
          !std::isfinite(data.right_deg) || config.sensor_grace_ms <= 0)
        return fail("ARM SENSOR");
    }
    if (!value.homed)
      return fail("NO ZERO");
    if (!std::isfinite(target_deg) || target_deg < config.minimum_deg || target_deg > config.maximum_deg)
      return fail("TARGET LIMIT");
    if (keep_low && target_deg != 0)
      return fail("TARGET LIMIT");
    if (down_preload_mV && (!keep_low || down_preload_mV < 0 ||
                            down_preload_mV > std::min(1500, config.maximum_down_mV) || timeout_ms > 3000))
      return fail("TOGGLE CONFIG");
    preload_mV = down_preload_mV;
    preload_paused = false;
    hold_zero = keep_low;
    correction_since = -1;
    first_feedback = true;
    contact_enabled = finish_on_contact;
    contact_since = -1;
    value.target_deg = target_deg;
    value.result = state::running;
    value.status = "MOVING";
    started = previous_update = now;
    sensor_bad_since = -1;
    timeout = timeout_ms;
    settle_started = -1;
    hold_started = -1;
    last_progress_ms = -1;
    if (fault)
      pause_for_sensor();
    else
      update();
    return value.result != state::error;
  }
  // 毫米入口：仅在实测三点区间内插值，禁止用猜测比例或外推驱动机构。
  bool LiftHeightTo(double height_mm, double timeout_ms) {
    if (busy())
      return false;
    value.height_requested = true;
    value.height_mapped = false;
    value.requested_height_mm = height_mm;
    if (!std::isfinite(timeout_ms) || timeout_ms <= 0)
      return fail("TIMEOUT CONFIG");
    if (config.height.point_count == 0)
      return fail("HEIGHT NOT CAL");
    if (config.height.point_count != 3 || !valid_config())
      return fail("HEIGHT CONFIG");
    const height_point* p = config.height.points;
    for (int i = 0; i < 3; ++i) {
      if (!std::isfinite(p[i].height_mm) || !std::isfinite(p[i].motor_deg) || p[i].height_mm < 0 ||
          p[i].motor_deg < config.minimum_deg || p[i].motor_deg > config.maximum_deg ||
          (i > 0 && (p[i].height_mm <= p[i - 1].height_mm || p[i].motor_deg <= p[i - 1].motor_deg)))
        return fail("HEIGHT CONFIG");
    }
    if (!std::isfinite(height_mm) || height_mm < p[0].height_mm || height_mm > p[2].height_mm)
      return fail("HEIGHT LIMIT");
    const int lo = height_mm <= p[1].height_mm ? 0 : 1;
    const double ratio = (height_mm - p[lo].height_mm) / (p[lo + 1].height_mm - p[lo].height_mm);
    const double degrees = p[lo].motor_deg + ratio * (p[lo + 1].motor_deg - p[lo].motor_deg);
    const bool accepted = LiftTo(degrees, timeout_ms);
    value.height_requested = value.height_mapped = true;
    value.requested_height_mm = height_mm;
    value.target_deg = degrees;
    return accepted;
  }
  void ReleasePreload() {
    if (!preload_mV || !busy())
      return;
    preload_mV = 0;
    // 预紧可能使传动略低于原始零位。下一次只允许向上退出这段余量。
    preload_recovery = true;
    hold_zero = false;
    value.left_mV = value.right_mV = 0;
    value.status = "LOW HOLD";
    value.result = state::done;
  }
  void cancel() {
    // 下一条抬臂命令可以直接接管预紧，此时编码器可能仍在正常下限以下。
    if (preload_mV && busy() && allowed)
      preload_recovery = true;
    preload_mV = 0;
    hold_zero = false;
    if (busy()) {
      value.result = state::cancelled;
      value.status = "CANCEL";
    }
    value.left_mV = value.right_mV = 0;
  }
  void fault(const char* reason) {
    fail(reason);
  }

 private:
  bool valid_config() const {
    const double numbers[] = {config.minimum_deg,
                              config.maximum_deg,
                              config.max_up_deg_s,
                              config.max_down_deg_s,
                              config.approach_deg,
                              config.up_capture_offset_deg,
                              config.up_tolerance_deg,
                              config.up_capture_lead_ms,
                              config.velocity_kP,
                              config.rate_filter_ms,
                              config.tolerance_deg,
                              config.limit_margin_deg,
                              config.stopped_deg_s,
                              config.settle_ms,
                              config.down_to_height_settle_ms,
                              config.contact_confirm_ms,
                              config.contact_motion_deg,
                              config.hold_capture_deg,
                              config.hold_recheck_ms,
                              config.hold_drift_deg,
                              config.maximum_gap_ms,
                              config.sensor_grace_ms,
                              config.assist_delay_ms,
                              config.assist_ramp_ms,
                              config.assist_progress_deg};
    for (double n : numbers)
      if (!std::isfinite(n))
        return false;
    return config.minimum_deg <= 0 && config.maximum_deg > 0 &&
           config.max_up_deg_s > 0 && config.max_down_deg_s > 0 && config.approach_deg > 0 &&
           config.velocity_kP > 0 && config.rate_filter_ms > 0 &&
           config.maximum_up_mV > 0 && config.maximum_up_mV <= 12000 && config.maximum_down_mV > 0 &&
           config.maximum_down_mV <= 12000 && config.limit_margin_deg >= 0 && config.tolerance_deg > 0 && config.stopped_deg_s > 0 &&
           config.up_approach_mV >= 0 && config.up_approach_mV <= config.up_cruise_mV &&
           config.up_cruise_mV <= config.maximum_up_mV && config.up_mV > 0 && config.up_mV <= 12000 &&
           config.up_capture_offset_deg >= 0 && config.up_capture_offset_deg <= config.up_tolerance_deg &&
           config.up_capture_lead_ms >= 0 &&
           config.up_stall_assist_mV >= 0 && config.up_stall_assist_mV <= config.maximum_up_mV &&
           config.down_approach_mV >= 0 &&
           config.down_approach_mV <= config.down_cruise_mV && config.down_cruise_mV <= config.maximum_down_mV &&
           config.hold_capture_deg > 0 && config.hold_capture_deg <= config.tolerance_deg &&
           config.hold_recheck_ms > 0 && config.hold_drift_deg > 0 &&
           config.contact_confirm_ms > 0 && config.contact_motion_deg > 0 &&
           config.settle_ms >= 0 && config.down_to_height_settle_ms >= 0 &&
           config.maximum_gap_ms > 0 && config.sensor_grace_ms >= 0 &&
           config.assist_delay_ms >= 0 && config.assist_ramp_ms > 0 && config.assist_progress_deg > 0 &&
           config.assist_minimum_mV > 0 && config.assist_minimum_mV <= 12000;
  }
  const char* feedback_fault() const {
    if (!have_frame) return "NO FRAME";
    if (!clock_valid) return "CLOCK";
    if (!data.arm_online) return "OFFLINE";
    if (!std::isfinite(data.left_deg - zero_left)) return "L POSITION";
    if (!std::isfinite(data.right_deg - zero_right)) return "R POSITION";
    if (!std::isfinite(data.left_deg_s)) return "L SPEED";
    if (!std::isfinite(data.right_deg_s)) return "R SPEED";
    if (std::fabs(data.left_deg_s) > 720) return "L SPEED RANGE";
    if (std::fabs(data.right_deg_s) > 720) return "R SPEED RANGE";
    return data.arm_valid ? nullptr : "INVALID FRAME";
  }
  void record_sensor_fault(const char* reason) {
    value.sensor_fault = reason;
    value.fault_left_deg_s = data.left_deg_s;
    value.fault_right_deg_s = data.right_deg_s;
  }
  bool stopped() const {
    return std::fabs(data.left_deg_s) <= config.stopped_deg_s &&
           std::fabs(data.right_deg_s) <= config.stopped_deg_s;
  }
  void pause_for_sensor() {
    contact_since = -1;
    if (sensor_bad_since < 0)
      sensor_bad_since = now;
    value.elapsed_ms = now - started;
    value.left_mV = value.right_mV = 0;
    value.reference_deg_s = 0;
    value.status = "ARM WAIT";
    last_progress_ms = -1;
    settle_started = -1;
    previous_update = now;
    if (value.elapsed_ms >= timeout)
      fail("TIMEOUT");
    else if (now - sensor_bad_since >= config.sensor_grace_ms)
      fail("ARM SENSOR");
  }
  int voltage(double raw) const {
    raw = std::max(-static_cast<double>(config.maximum_down_mV),
                   std::min(static_cast<double>(config.maximum_up_mV), raw));
    // 共轴两台必须始终同电压；任一编码器触及方向边界，两台一起停止。
    if ((raw < 0 && (value.left_deg <= config.minimum_deg || value.right_deg <= config.minimum_deg)) ||
        (raw > 0 && (value.left_deg >= config.maximum_deg || value.right_deg >= config.maximum_deg)))
      return 0;
    return static_cast<int>(raw);
  }
  void apply_upward_assist(double remaining_deg) {
    if (value.left_mV < config.assist_minimum_mV) {
      last_progress_ms = -1;
      return;
    }
    // 两侧有任一侧继续上升就重新计时。经过一段停滞后才渐进补力。
    const bool start_tracking = last_progress_ms < 0;
    const double positions[] = {value.left_deg, value.right_deg};
    for (int side = 0; side < 2; ++side) {
      if (start_tracking || positions[side] - progress_deg[side] >= config.assist_progress_deg) {
        progress_deg[side] = positions[side];
        last_progress_ms = now;
      }
    }
    if (value.reference_deg_s > 0 && remaining_deg <= config.approach_deg + config.hold_capture_deg &&
        stopped()) {
      const double ramp = (now - last_progress_ms - config.assist_delay_ms) / config.assist_ramp_ms;
      const double assist = std::min(1.0, std::max(0.0, ramp));
      value.left_mV = value.right_mV = voltage(value.left_mV + config.up_stall_assist_mV * assist);
    }
  }
  void track_settle(bool ready) {
    if (!ready) {
      settle_started = -1;
      return;
    }
    if (settle_started < 0 ||
        std::fabs(value.left_deg - settle_left_deg) > config.hold_drift_deg ||
        std::fabs(value.right_deg - settle_right_deg) > config.hold_drift_deg) {
      settle_started = now;
      settle_left_deg = value.left_deg;
      settle_right_deg = value.right_deg;
    }
    if (now - settle_started >= settle_duration) {
      value.result = state::done;
      value.status = "DONE";
    }
  }
  void update_raise() {
    const double low = std::min(value.left_deg, value.right_deg);
    const double high = std::max(value.left_deg, value.right_deg);
    const double upper = std::min(config.maximum_deg, value.target_deg + config.up_tolerance_deg);
    const double brake_at = std::min(upper, value.target_deg + 5.);
    const double capture = std::min(brake_at, value.target_deg + config.up_capture_offset_deg);
    const bool in_window = low >= value.target_deg && high <= upper;
    const bool quiet = stopped();
    // 已越过目标时，速度较高则提前切入 hold，给惯性留出上边界余量。
    const double travel = std::max(data.left_deg_s, data.right_deg_s) * config.up_capture_lead_ms / 1000;
    const bool approach_upper = in_window && high + travel >= brake_at;
    if (hold_started < 0 && (low >= capture || high >= brake_at || (in_window && quiet) || approach_upper))
      hold_started = now;
    // 等回弹结束再补抬。高侧达到上边界时停止施加电压，由原 timeout 收尾。
    if (hold_started >= 0 && now - hold_started >= config.hold_recheck_ms &&
        quiet && low < value.target_deg && high < brake_at)
      hold_started = -1;
    if (hold_started >= 0) {
      value.left_mV = value.right_mV = 0;
      value.status = in_window ? "SETTLING" : "HOLDING";
      track_settle(in_window && quiet);
    } else {
      value.left_mV = value.right_mV = config.up_mV;
      value.status = "MOVING";
      track_settle(false);
    }
  }
  // 翻 Toggle 时由电机 hold 保持低位。回弹超过外圈才短时补压，任一侧触底就撤压。
  void maintain_zero() {
    const double high = std::max(value.left_deg, value.right_deg);
    if (std::min(value.left_deg, value.right_deg) < config.minimum_deg - config.limit_margin_deg ||
        high > config.maximum_deg + config.limit_margin_deg) {
      fail("POSITION LIMIT");
      return;
    }
    if (high <= config.hold_capture_deg)
      correction_since = -1;
    else if (high > config.tolerance_deg && correction_since < 0)
      correction_since = now;
    // 同一次回弹只补压一次，超时后原位保持，回到低位才允许再次补压。
    const bool trim = correction_since >= 0 && now - correction_since < config.hold_recheck_ms;
    value.left_mV = value.right_mV = trim ? voltage(-config.down_approach_mV) : 0;
    value.status = trim ? "LOW TRIM" : "LOW HOLD";
  }
  void update_lower() {
    if (hold_zero) {
      const double high = std::max(value.left_deg, value.right_deg);
      if (high <= config.tolerance_deg) {
        const bool low = high <= config.hold_capture_deg;
        value.left_mV = value.right_mV = low ? 0 : voltage(-config.down_approach_mV);
        value.status = low ? "SETTLING" : "LOW TRIM";
        track_settle(low);
        return;
      }
    }
    const double error = value.target_deg - value.position_deg();
    const double remaining_deg = std::fabs(error);
    const bool in_window = remaining_deg <= config.tolerance_deg;
    const bool capture = !hold_zero && (remaining_deg <= config.hold_capture_deg ||
                         (in_window && (contact_enabled || value.target_deg == 0 || stopped())));
    if (hold_started < 0 && capture)
      hold_started = now;
    if (hold_started >= 0 && (in_window || now - hold_started < config.hold_recheck_ms)) {
      value.left_mV = value.right_mV = 0;
      value.status = in_window ? "SETTLING" : "HOLDING";
      // 保留下降时按角度变化判断停稳，避免回零速度瞬时跳动影响放料。
      track_settle(in_window);
    } else {
      hold_started = -1;
      settle_started = -1;
      value.status = "MOVING";
      const double fraction = std::min(1.0, (remaining_deg - config.hold_capture_deg) / config.approach_deg);
      const bool up = error > 0;
      const int near_mV = up ? config.up_approach_mV : config.down_approach_mV;
      const int cruise_mV = up ? config.up_cruise_mV : config.down_cruise_mV;
      const double feedforward = std::copysign(near_mV + (cruise_mV - near_mV) * fraction, error);
      value.reference_deg_s = std::copysign((up ? config.max_up_deg_s : config.max_down_deg_s) * fraction, error);
      const double raw = feedforward + config.velocity_kP * (value.reference_deg_s - value.measured_deg_s);
      if (!std::isfinite(raw)) {
        fail("CONTROL");
        return;
      }
      value.left_mV = value.right_mV = voltage(raw);
    }
    apply_upward_assist(remaining_deg);
    if (contact_enabled)
      check_placement_contact(error);
  }
  void check_placement_contact(double error) {
    // 跳过启动间隙。用两侧编码器的实际位移判断，瞬时转速波动不重置确认时间。
    if (value.elapsed_ms < 80 || error >= -config.tolerance_deg || value.left_mV >= 0 || value.right_mV >= 0) {
      contact_since = -1;
      return;
    }
    if (contact_since < 0 || std::fabs(value.left_deg - contact_left_deg) > config.contact_motion_deg ||
        std::fabs(value.right_deg - contact_right_deg) > config.contact_motion_deg) {
      contact_since = now;
      contact_left_deg = value.left_deg;
      contact_right_deg = value.right_deg;
    } else if (now - contact_since >= config.contact_confirm_ms) {
      value.left_mV = value.right_mV = 0;
      value.reference_deg_s = 0;
      value.result = state::done;
      value.status = "CONTACT";
    }
  }
  // 翻筒预紧及随后向上退出时的异常行程边界，独立于撤压点和普通升降下限。
  double preload_limit() const {
    return config.minimum_deg - 6.0;
  }
  void update() {
    const double dt = now - previous_update;
    previous_update = now;
    value.elapsed_ms = now - started;
    const double low = std::min(value.left_deg, value.right_deg);
    if (first_feedback) {
      // 首个有效样本决定升降方向和放料判据，等待坏帧恢复不重置动作超时。
      first_feedback = false;
      raising = value.target_deg > 0 && value.target_deg > low;
      const bool lowering = !raising && value.target_deg > 0 && value.target_deg < value.position_deg();
      settle_duration = lowering ? config.down_to_height_settle_ms : config.settle_ms;
      contact_enabled = contact_enabled && lowering;
      if (contact_enabled)
        settle_duration = std::min(60., settle_duration);
      value.measured_deg_s = 0.5 * data.left_deg_s + 0.5 * data.right_deg_s;
    }
    const double lower_limit = config.minimum_deg - config.limit_margin_deg;
    if (!raising || low >= lower_limit)
      preload_recovery = false;
    const double minimum = (preload_mV || preload_recovery) ? preload_limit() : lower_limit;
    if (low < minimum || std::max(value.left_deg, value.right_deg) > config.maximum_deg + config.limit_margin_deg) {
      fail("POSITION LIMIT");
      return;
    }
    if (preload_mV) {
      // 翻筒预紧独立于平时的回零动作，短暂触底后仍可恢复下压。
      value.reference_deg_s = 0;
      value.measured_deg_s = .5 * data.left_deg_s + .5 * data.right_deg_s;
      if (value.elapsed_ms >= timeout) {
        ReleasePreload();
        value.status = "LOW TIMER";
        return;
      }
      // 按两侧各自的下行速度预估 40 ms，较低一侧决定两台电机的预紧电压。
      constexpr double lead_s = 0.040;
      const double projected = std::min(value.left_deg + std::min(0., data.left_deg_s) * lead_s,
                                        value.right_deg + std::min(0., data.right_deg_s) * lead_s);
      const double pause_deg = config.minimum_deg - 3.6;
      const double resume_deg = config.minimum_deg - 3.0;
      constexpr double taper_deg = 1.0;
      // 预计低于 -2.6° 开始减压。实际触底后只暂停预紧，回弹到 -3.0° 再恢复。
      if (low <= pause_deg)
        preload_paused = true;
      else if (low >= resume_deg)
        preload_paused = false;
      const double scale = std::max(0., std::min(1., (projected - pause_deg) / taper_deg));
      const int down_mV = preload_paused ? 0 : static_cast<int>(std::round(preload_mV * scale));
      value.left_mV = value.right_mV = -down_mV;
      value.status = down_mV == 0 ? "LOW PAUSE" : down_mV < preload_mV ? "TOGGLE SOFT" : "TOGGLE DOWN";
      return;
    }
    if (value.elapsed_ms > timeout) {
      fail("TIMEOUT");
      return;
    }
    const double rate = 0.5 * data.left_deg_s + 0.5 * data.right_deg_s;
    value.measured_deg_s += (rate - value.measured_deg_s) * dt / (config.rate_filter_ms + dt);
    value.reference_deg_s = 0;
    if (raising)
      update_raise();
    else
      update_lower();
    // 截止时刻已满足到位/停稳可 DONE，仍在运行立即撤压。
    if (busy() && value.elapsed_ms >= timeout)
      fail("TIMEOUT");
  }
  bool fail(const char* reason) {
    value.result = state::error;
    value.status = reason;
    value.left_mV = value.right_mV = 0;
    return false;
  }
  lift_config config;
  lift_info value;
  feedback data;
  bool have_frame = false, allowed = false, clock_valid = false, raising = false;
  double now = 0, zero_left = 0, zero_right = 0, started = 0, timeout = 0, settle_started = -1;
  bool contact_enabled = false, first_feedback = false;
  bool hold_zero = false;
  int preload_mV = 0;
  bool preload_paused = false;
  bool preload_recovery = false;
  double correction_since = -1;
  double contact_since = -1, contact_left_deg = 0, contact_right_deg = 0;
  double settle_left_deg = 0, settle_right_deg = 0, settle_duration = 0;
  double last_progress_ms = -1;
  double progress_deg[2] = {};
  double previous_update = 0, hold_started = -1, sensor_bad_since = -1;
};

// 夹爪与抬升调试放在同一文件；此处只计算输出，由主循环统一写电机。
class claw_controller {
 public:
  void configure(const claw_config& next) {
    config = next;
    cancel();
  }
  const claw_info& info() const {
    return value;
  }
  bool busy() const {
    return value.result == state::running;
  }
  void reject(const char* reason) {
    if (!busy())
      fail(reason);
  }

  void observe(bool motor_online, bool permitted, double time_ms) {
    online = motor_online;
    allowed = permitted;
    const double gap = have_frame ? time_ms - now : 0;
    clock_valid =
        std::isfinite(time_ms) && time_ms >= 0 && (!have_frame || (gap >= 0 && gap <= config.maximum_gap_ms));
    now = time_ms;
    have_frame = true;
    if ((busy() || value.millivolts != 0) && (!clock_valid || !online)) {
      fail(!clock_valid ? "CLOCK/STALE" : "MOTOR OFF");
      return;
    }
    if (!allowed) {
      cancel();
      return;
    }
    if (busy())
      update();
  }

  // duration 与 timeout 均为毫秒；timeout 必须显式指定，运行中拒绝覆盖。
  bool ClawOpen(double duration_ms, double timeout_ms) {
    return start(duration_ms, timeout_ms, -1, "OPENING");
  }
  bool ClawClose(double duration_ms, double timeout_ms) {
    return start(duration_ms, timeout_ms, 1, "CLOSING");
  }
  void cancel() {
    if (busy()) {
      value.result = state::cancelled;
      value.status = "CANCEL";
    }
    value.millivolts = 0;
  }

 private:
  bool valid_config() const {
    return config.voltage_mV > 0 && config.voltage_mV <= 12000 && config.hold_mV >= 0 &&
           config.hold_mV <= config.voltage_mV && std::isfinite(config.maximum_duration_ms) &&
           config.maximum_duration_ms > 0 && std::isfinite(config.maximum_gap_ms) &&
           config.maximum_gap_ms > 0;
  }
  bool start(double duration_ms, double timeout_ms, int sign, const char* status) {
    if (busy())
      return false;
    if (!valid_config())
      return fail("CONFIG");
    if (!std::isfinite(duration_ms) || duration_ms < 0 || duration_ms > config.maximum_duration_ms)
      return fail("DURATION CONFIG");
    if (!std::isfinite(timeout_ms) || timeout_ms <= 0)
      return fail("TIMEOUT CONFIG");
    if (!have_frame || !clock_valid || !allowed || !online)
      return fail("DISABLED/FEEDBACK");
    value = claw_info();
    value.result = state::running;
    value.status = status;
    value.duration_ms = duration_ms;
    started = now;
    timeout = timeout_ms;
    direction = sign;
    update();
    return value.result != state::error;
  }
  void update() {
    value.elapsed_ms = now - started;
    // 截止时刻完成可DONE；迟到或截止时尚未完成均超时，DONE不证明夹持成功。
    if (value.elapsed_ms > timeout || (value.elapsed_ms >= timeout && value.elapsed_ms < value.duration_ms)) {
      fail("TIMEOUT");
      return;
    }
    if (value.elapsed_ms >= value.duration_ms) {
      value.result = state::done;
      value.millivolts = direction > 0 ? config.hold_mV : 0;
      value.status = value.millivolts != 0 ? "GRIP" : "DONE";
      return;
    }
    value.millivolts = direction * config.voltage_mV;
  }
  bool fail(const char* reason) {
    value.result = state::error;
    value.status = reason;
    value.millivolts = 0;
    return false;
  }
  claw_config config;
  claw_info value;
  bool have_frame = false, online = false, allowed = false, clock_valid = false;
  double now = 0, started = 0, timeout = 0;
  int direction = 0;
};

inline drive::motion_state RouteState(state value) {
  switch (value) {
    case state::running:
      return drive::motion_state::running;
    case state::done:
      return drive::motion_state::done;
    case state::cancelled:
      return drive::motion_state::cancelled;
    case state::error:
      return drive::motion_state::error;
    default:
      return drive::motion_state::idle;
  }
}

// 每轮先 Observe 输入快照，调度器再 Update；没有新反馈时禁止继续使用旧数据。
class lift_adapter : public mechanism::controller {
 public:
  explicit lift_adapter(const lift_config& settings = lift_config()) {
    control.configure(settings);
  }
  void Observe(const feedback& frame, bool permitted, double now) {
    data = frame;
    allowed = permitted;
    observed_ms = now;
    have_frame = true;
    if (!control.busy() || !permitted)
      Update(now);
  }
  bool Start(int preset_id, double timeout_ms, double now) override {
    Update(now);
    if (!have_frame || !std::isfinite(now) || now != observed_ms)
      return false;
    if (preset_id != preset::lift_start && preset_id != preset::lift_raised) {
      control.fault("LIFT PRESET");
      return false;
    }
    return control.LiftTo(preset_id == preset::lift_start ? LIFT_START_DEG : LIFT_RAISED_DEG, timeout_ms);
  }
  bool Start(const mechanism::request& action, double timeout_ms, double now) override {
    if (action.kind == mechanism::operation::preset)
      return Start(action.preset, timeout_ms, now);
    Update(now);
    if (!have_frame || !std::isfinite(now) || now != observed_ms)
      return false;
    if (action.kind == mechanism::operation::toggle_preload) {
      if (!std::isfinite(action.volts) || action.volts < .001 || action.volts > 1.5) {
        control.fault("TOGGLE CONFIG");
        return false;
      }
      return control.LiftTo(0, timeout_ms, false, true, static_cast<int>(std::round(action.volts * 1000)));
    }
    if (action.kind != mechanism::operation::lift_angle) {
      control.fault("LIFT ACTION");
      return false;
    }
    return control.LiftTo(action.target, timeout_ms, action.finish_on_contact, action.hold_zero);
  }
  void Update(double now) override {
    if (!have_frame || !std::isfinite(now) || now != observed_ms) {
      control.fault("LIFT STALE");
      return;
    }
    control.observe(data, allowed, now);
    // 只建立一次起点，断线恢复不得悄悄把当前位置重新当成机械零点。
    if (!zeroed && control.zero_here(true))
      zeroed = true;
  }
  mechanism::status Info() const override {
    mechanism::status result;
    result.state = RouteState(control.info().result);
    result.reason = control.info().status;
    result.command.motor_mV = control.info().left_mV;
    result.arm_deg = control.info().position_deg();
    result.command.stop = manual::stopping::hold;
    return result;
  }
  const lift_info& LiftInfo() const {
    return control.info();
  }
  void ReleasePreload() override {
    control.ReleasePreload();
  }
  void Cancel() override {
    control.cancel();
  }

 private:
  lift_controller control;
  feedback data;
  bool allowed = false, have_frame = false, zeroed = false;
  double observed_ms = -1;
};

class claw_adapter : public mechanism::controller {
 public:
  explicit claw_adapter(int close_direction) : direction(close_direction) {}
  void Observe(bool online, bool permitted, double now) {
    motor_online = online;
    allowed = permitted;
    observed_ms = now;
    have_frame = true;
    if (!control.busy() || !permitted)
      Update(now);
  }
  bool Start(int preset_id, double timeout_ms, double now) override {
    Update(now);
    if (direction != 1 && direction != -1) {
      control.reject("CLAW DIRECTION");
      return false;
    }
    if (control.busy())
      return false;
    control.configure(claw_config());  // 预设始终恢复原6V，不能继承上一条直接动作的电压。
    if (preset_id == preset::claw_open)
      return control.ClawOpen(CLAW_OPEN_MS, timeout_ms);
    if (preset_id == preset::claw_close)
      return control.ClawClose(CLAW_CLOSE_MS, timeout_ms);
    control.reject("CLAW PRESET");
    return false;
  }
  bool Start(const mechanism::request& action, double timeout_ms, double now) override {
    if (action.kind == mechanism::operation::preset)
      return Start(action.preset, timeout_ms, now);
    Update(now);
    if ((direction != 1 && direction != -1) || !std::isfinite(action.volts) || action.volts <= 0 ||
        action.volts > 12 || !std::isfinite(action.hold_volts) || action.hold_volts < 0 ||
        action.hold_volts > action.volts) {
      control.reject("CLAW VOLTAGE/DIR");
      return false;
    }
    if (action.kind != mechanism::operation::claw_open && action.kind != mechanism::operation::claw_close) {
      control.reject("CLAW ACTION");
      return false;
    }
    if (control.busy())
      return false;
    claw_config settings;
    settings.voltage_mV = static_cast<int>(std::round(action.volts * 1000));
    settings.hold_mV = static_cast<int>(std::round(action.hold_volts * 1000));
    control.configure(settings);
    return action.kind == mechanism::operation::claw_open ? control.ClawOpen(action.target, timeout_ms)
                                                          : control.ClawClose(action.target, timeout_ms);
  }
  void Update(double now) override {
    if (!have_frame || !std::isfinite(now) || now != observed_ms) {
      control.observe(false, false, now);
      return;
    }
    control.observe(motor_online, allowed, now);
  }
  mechanism::status Info() const override {
    mechanism::status result;
    result.state = RouteState(control.info().result);
    result.reason = control.info().status;
    result.command.motor_mV = direction * control.info().millivolts;
    result.command.stop = manual::stopping::hold;
    return result;
  }
  const claw_info& ClawInfo() const {
    return control.info();
  }
  void Cancel() override {
    control.cancel();
  }

 private:
  claw_controller control;
  int direction;
  bool motor_online = false, allowed = false, have_frame = false;
  double observed_ms = -1;
};
}  // 机构算法与适配器
