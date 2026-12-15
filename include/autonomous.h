#pragma once

#include "drive-straight.h"
#include "performance-config.h"
#include "drive-turn.h"
#include "drive-corner.h"
#include "drive-rolling.h"
#include "mechanism-control.h"
#include <initializer_list>
#include <cstring>

namespace drive {
using push_state = motion_state;
struct push_config {
  double maximum_duration_ms = 5000;
  double stale_ms = 100, max_update_ms = 200;
  double wheel_tolerance_rpm = 5, settle_ms = 100, settle_timeout_ms = 1500;
};
struct push_info {
  push_state state = push_state::idle;
  const char* status = "READY";
  double time_ms = 0, elapsed_ms = 0, duration_ms = 0;
  double left_rpm = 0, right_rpm = 0;
  bool settling = false;
  int left_mV = 0, right_mV = 0;
};

// 定时推靠：两侧同电压，正值车头对接，负值车尾贴墙，允许接触后停转。
// 只计算输出；时间到先撤电压，确认停稳后才把底盘交给下一个动作。
class push_controller {
 public:
  void Configure(const push_config& value) {
    config = value;
    Reset();
    have_frame = have_sample = false;
  }
  const push_info& Info() const {
    return info;
  }
  // 只用仍在倒推时的测速判定接触，撤压后的自然停车不算。
  bool RearContactLikely() const {
    return reversed && slow_since >= 0 && slow_until - slow_since >= 40 &&
           started_at + info.duration_ms - slow_until <= 60;
  }
  void Observe(const straight_feedback& value, bool permitted, double now_ms) {
    frame = value;
    allowed = permitted;
    now = now_ms;
    have_frame = true;
    if (value.velocity.valid && std::isfinite(value.velocity.time_ms) &&
        (!have_sample || value.velocity.sequence != sequence)) {
      if (credit_powered_stop && have_sample && now_ms - received_at > config.stale_ms)
        settled_at = -1;
      received_at = now_ms;
      sequence = value.velocity.sequence;
      have_sample = true;
    }
  }
  bool EntrySpeedReady(double volts, double moving_limit_rpm) const {
    const double left = frame.velocity.left_rpm, right = frame.velocity.right_rpm;
    if (frame.stopped && std::fabs(left) <= config.wheel_tolerance_rpm &&
        std::fabs(right) <= config.wheel_tolerance_rpm)
      return true;
    const double direction = volts > 0 ? 1 : -1;
    return moving_limit_rpm > 0 && direction * left >= 0 && direction * right >= 0 &&
           std::max(std::fabs(left), std::fabs(right)) <= moving_limit_rpm;
  }
  bool StartPushFor(double duration_ms, double volts, bool count_stop_during_push = false,
                    double moving_limit_rpm = 0) {
    if (info.state == push_state::running)
      return false;
    if (!Positive(config.maximum_duration_ms) || !Positive(config.stale_ms) ||
        !Positive(config.max_update_ms) || !Positive(config.wheel_tolerance_rpm) ||
        !Nonnegative(config.settle_ms) || !Positive(config.settle_timeout_ms) || !Nonnegative(duration_ms) ||
        duration_ms > config.maximum_duration_ms || !std::isfinite(volts) || std::fabs(volts) < .001 ||
        std::fabs(volts) > 12)
      return Fail("PUSH CONFIG");
    if (!Check())
      return false;
    if (!Nonnegative(moving_limit_rpm) || moving_limit_rpm > 600)
      return Fail("PUSH CONFIG");
    if (!EntrySpeedReady(volts, moving_limit_rpm))
      return Fail("MOVING");
    info = push_info();
    info.duration_ms = duration_ms;
    info.time_ms = now;
    started_at = previous_time = now;
    reversed = false;
    slow_since = slow_until = -1;
    settled_at = -1;
    credit_powered_stop = count_stop_during_push;
    voltage = static_cast<int>(std::lround(volts * 1000));
    info.state = duration_ms == 0 ? push_state::done : push_state::running;
    info.status = duration_ms == 0 ? "DONE" : "PUSH";
    Update();
    return info.state != push_state::error;
  }
  void Update() {
    if (info.state != push_state::running)
      return;
    if (!Check())
      return;
    if (now < previous_time || now - previous_time > config.max_update_ms) {
      Fail("CLOCK ERR");
      return;
    }
    previous_time = now;
    info.time_ms = now;
    info.elapsed_ms = now - started_at;
    info.left_rpm = frame.velocity.left_rpm;
    info.right_rpm = frame.velocity.right_rpm;
    const bool powered = info.elapsed_ms < info.duration_ms;
    if (powered && voltage < 0 && received_at > started_at) {
      if (info.left_rpm < -40 && info.right_rpm < -40)
        reversed = true;
      if (reversed && std::max(std::fabs(info.left_rpm), std::fabs(info.right_rpm)) <= 25) {
        if (slow_since < 0 || received_at - slow_until > 60)
          slow_since = received_at;
        slow_until = received_at;
      } else {
        slow_since = -1;
      }
    }
    const bool stopped = frame.stopped && std::fabs(info.left_rpm) <= config.wheel_tolerance_rpm &&
                         std::fabs(info.right_rpm) <= config.wheel_tolerance_rpm;
    // 试车档允许顶靠期间累计停稳；重复的测速快照不增加已确认的静止时长。
    const double stop_clock = credit_powered_stop ? std::max(started_at, received_at) : now;
    if (!stopped)
      settled_at = -1;
    else if ((!powered || credit_powered_stop) && settled_at < 0)
      settled_at = stop_clock;
    if (powered) {
      info.left_mV = info.right_mV = voltage;
      info.status = "PUSH";
      return;
    }
    info.left_mV = info.right_mV = 0;
    info.settling = true;
    info.status = "PUSH SETTLE";
    if (stopped && stop_clock - settled_at >= config.settle_ms) {
      info.state = push_state::done;
      info.status = "DONE";
      info.settling = false;
      return;
    }
    if (info.elapsed_ms >= info.duration_ms + config.settle_timeout_ms)
      Fail("PUSH STOP TIMEOUT");
  }
  void Cancel() {
    if (info.state == push_state::running) {
      info.state = push_state::cancelled;
      info.status = "CANCEL";
    }
    info.left_mV = info.right_mV = 0;
    info.settling = false;
  }
  void Reset() {
    Cancel();
    info = push_info();
  }

 private:
  static bool Positive(double value) {
    return std::isfinite(value) && value > 0;
  }
  static bool Nonnegative(double value) {
    return std::isfinite(value) && value >= 0;
  }
  bool Check() {
    if (!have_frame || !allowed)
      return Fail("DISABLED");
    if (!Nonnegative(now))
      return Fail("CLOCK ERR");
    if (!frame.motors_online)
      return Fail("MOTOR OFF");
    if (!frame.inertial_ready || !std::isfinite(frame.heading_deg))
      return Fail("IMU ERROR");
    if (!frame.position.valid || !std::isfinite(frame.position.left_deg) ||
        !std::isfinite(frame.position.right_deg))
      return Fail("POSITION ERR");
    if (!have_sample || !frame.velocity.valid || !Nonnegative(frame.velocity.time_ms) ||
        !std::isfinite(frame.velocity.left_rpm) || !std::isfinite(frame.velocity.right_rpm) ||
        now < received_at || now - received_at > config.stale_ms)
      return Fail("SPEED ERR");
    return true;
  }
  bool Fail(const char* reason) {
    info.state = push_state::error;
    info.status = reason;
    info.left_mV = info.right_mV = 0;
    info.settling = false;
    return false;
  }
  push_config config;
  bool credit_powered_stop = false;
  push_info info;
  straight_feedback frame;
  bool allowed = false, have_frame = false, have_sample = false;
  unsigned int sequence = 0;
  int voltage = 0;
  double now = 0, started_at = 0, previous_time = 0, received_at = 0, settled_at = -1;
  bool reversed = false;
  double slow_since = -1, slow_until = -1;
};
}  // 底盘动作命名空间

namespace route {
constexpr double DEFAULT_DRIVE_RPM = config::ROUTE_DRIVE_RPM;
constexpr double DEFAULT_TURN_RPM = config::ROUTE_TURN_RPM;
constexpr double DEFAULT_PUSH_VOLTS = 4.0;
enum class action {
  straight,
  turn,
  heading,
  corner,
  wait,
  push,
  point,
  swing,
  drive_turn_drive,
  mechanism_start,
  mechanism_wait,
  straight_trigger,
  rolling_to_pose,
  rolling_to_heading,
  goal_heading
};
enum class turn_mode { stop, rolling };
enum class pace { normal, sprint };
enum class wall_mode { off, record_only, apply };
enum class fault_policy { stop, continue_route };
struct command {
  explicit command(action value, double timeout) : kind(value), timeout_ms(timeout) {}
  action kind;
  double timeout_ms;  // 整个命令的执行上限，毫秒；路线必须显式填写。
  double distance_mm = 0, angle_deg = 0, before_mm = 0, after_mm = 0;
  double x_mm = 0, y_mm = 0, duration_ms = 0, volts = DEFAULT_PUSH_VOLTS;
  double point_exit_tolerance_mm = 0;  // 直行完成后的点位验收半径，0 沿用默认值。
  double push_handoff_mm = 0;  // 本段直行接下一步同向推靠时可用的提前交接距离。
  double push_entry_limit_rpm = 0;  // 0 要求停稳；正值允许两侧以此上限同向进入推靠。
  wall_mode rear_wall = wall_mode::off;
  double wall_heading_deg = 0, wall_normal_mm = 0;
  bool reverse_point = false;  // 倒车到点时，先将车尾对准目标。
  double maximum_rpm = DEFAULT_DRIVE_RPM, turn_rpm = DEFAULT_TURN_RPM;
  double entry_speed_mm_s = 200;
  double via_heading_deg = 0, first_entry_mm_s = 0;
  bool single_turn_to_pose = false;
  bool stop_at_goal = false;  // 绝对航向组合动作的出弯直线遇阻时结束整条路线。
  double goal_sprint_ms = 0;  // 仅用于中场末段，0 保留常规控制和到点验收。
  turn_mode transition = turn_mode::stop;
  drive::pivot_side fixed_side = drive::pivot_side::none;
  mechanism::channel mechanism_channel = mechanism::channel::arm;
  int preset = 0;
  mechanism::request mechanism_request;
  double trigger_mm = 0, mechanism_timeout_ms = 0;
};
// 仅给指定的倒推附加校正，沿用推靠的超时和 STEP。
inline command AtRearWall(command push, double heading_deg, double normal_mm,
                          wall_mode mode = wall_mode::apply) {
  push.rear_wall = mode;
  push.wall_heading_deg = heading_deg;
  push.wall_normal_mm = normal_mm;
  return push;
}
// 启动后立即推进路线；timeout属于后台机构动作，等候另用WaitMechanism。
inline command StartMechanism(mechanism::channel channel, int preset, double timeout_ms) {
  command result(action::mechanism_start, timeout_ms);
  result.mechanism_channel = channel;
  result.preset = preset;
  return result;
}
inline command WaitMechanism(mechanism::channel channel, double timeout_ms) {
  command result(action::mechanism_wait, timeout_ms);
  result.mechanism_channel = channel;
  return result;
}
// 直接参数动作仍进入统一调度，启动后与底盘并行；等待用WaitMechanism。
inline command LiftTo(double target_deg, double timeout_ms) {
  command result(action::mechanism_start, timeout_ms);
  result.mechanism_channel = mechanism::channel::arm;
  result.mechanism_request.kind = mechanism::operation::lift_angle;
  result.mechanism_request.target = target_deg;
  return result;
}
inline command HoldArmDown(double timeout_ms) {
  command result = LiftTo(0, timeout_ms);
  result.mechanism_request.hold_zero = true;
  return result;
}
// 电压大小和timeout必须显式指定，方向由Open/Close与硬件配置处理。
inline command ClawOpen(double duration_ms, double volts, double timeout_ms) {
  command result(action::mechanism_start, timeout_ms);
  result.mechanism_channel = mechanism::channel::claw;
  result.mechanism_request.kind = mechanism::operation::claw_open;
  result.mechanism_request.target = duration_ms;
  result.mechanism_request.volts = volts;
  return result;
}
inline command ClawClose(double duration_ms, double volts, double timeout_ms) {
  command result = ClawOpen(duration_ms, volts, timeout_ms);
  result.mechanism_request.kind = mechanism::operation::claw_close;
  return result;
}
inline command ClawClose(double duration_ms, double volts, double hold_volts, double timeout_ms) {
  command result = ClawClose(duration_ms, volts, timeout_ms);
  result.mechanism_request.hold_volts = hold_volts;
  return result;
}
// trigger_mm为本段从起点起的非负距离，倒车也按行程大小；两个预算均必填。
inline command DriveStraightWithTrigger(double distance_mm, double maximum_rpm, double trigger_mm,
                                        mechanism::channel channel, int preset, double mechanism_timeout_ms,
                                        double timeout_ms) {
  command result(action::straight_trigger, timeout_ms);
  result.distance_mm = distance_mm;
  result.maximum_rpm = maximum_rpm;
  result.trigger_mm = trigger_mm;
  result.mechanism_channel = channel;
  result.preset = preset;
  result.mechanism_timeout_ms = mechanism_timeout_ms;
  return result;
}
inline command DriveStraight(double distance_mm, double maximum_rpm, double timeout_ms) {
  command result(action::straight, timeout_ms);
  result.distance_mm = distance_mm;
  result.maximum_rpm = maximum_rpm;
  return result;
}
inline command Turn(double angle_deg, double maximum_rpm, double timeout_ms) {
  command result(action::turn, timeout_ms);
  result.angle_deg = angle_deg;
  result.maximum_rpm = maximum_rpm;
  return result;
}
inline command TurnToHeading(double heading_deg, double maximum_rpm, double timeout_ms) {
  command result = Turn(heading_deg, maximum_rpm, timeout_ms);
  result.kind = action::heading;
  return result;
}
// 执行到这一拍再按车心求方位。估计不可用时沿用原路线的绝对航向。
inline command TurnToGoal(double x_mm, double y_mm, double fallback_deg, double maximum_rpm, double timeout_ms) {
  command result = TurnToHeading(fallback_deg, maximum_rpm, timeout_ms);
  result.kind = action::goal_heading;
  result.x_mm = x_mm;
  result.y_mm = y_mm;
  return result;
}
inline command DriveCorner(double before_mm, double angle_deg, double after_mm, double maximum_rpm,
                           double timeout_ms) {
  command result(action::corner, timeout_ms);
  result.before_mm = before_mm;
  result.angle_deg = angle_deg;
  result.after_mm = after_mm;
  result.maximum_rpm = maximum_rpm;
  return result;
}
inline command MoveToPoint(double x_mm, double y_mm, double maximum_rpm, double turn_rpm, double timeout_ms) {
  command result(action::point, timeout_ms);
  result.x_mm = x_mm;
  result.y_mm = y_mm;
  result.maximum_rpm = maximum_rpm;
  result.turn_rpm = turn_rpm;
  return result;
}
inline command MoveToWaypoint(double x_mm, double y_mm, double maximum_rpm, double turn_rpm,
                              double exit_tolerance_mm, double timeout_ms) {
  command result = MoveToPoint(x_mm, y_mm, maximum_rpm, turn_rpm, timeout_ms);
  result.point_exit_tolerance_mm = exit_tolerance_mm;
  return result;
}
inline command ReverseToPoint(double x_mm, double y_mm, double maximum_rpm, double turn_rpm, double timeout_ms) {
  command result = MoveToPoint(x_mm, y_mm, maximum_rpm, turn_rpm, timeout_ms);
  result.reverse_point = true;
  return result;
}
inline command Swing(double angle_deg, drive::pivot_side fixed, double maximum_rpm, double timeout_ms) {
  command result = Turn(angle_deg, maximum_rpm, timeout_ms);
  result.kind = action::swing;
  result.fixed_side = fixed;
  return result;
}
inline command Wait(double milliseconds, double timeout_ms) {
  command result(action::wait, timeout_ms);
  result.duration_ms = milliseconds;
  return result;
}
// stop分三步停稳交接；相邻rolling组合自动连成一条路线，仅最后停车。
inline command DriveTurnDrive(double before_mm, double angle_deg, double after_mm, turn_mode mode,
                              double entry_mm_s, double maximum_rpm, double timeout_ms) {
  command result(action::drive_turn_drive, timeout_ms);
  result.before_mm = before_mm;
  result.angle_deg = angle_deg;
  result.after_mm = after_mm;
  result.transition = mode;
  result.entry_speed_mm_s = entry_mm_s;
  result.maximum_rpm = maximum_rpm;
  return result;
}
// 首段允许倒车，走完指定距离后边换向边转到绝对航向，再沿该方向前进。
inline command DriveTurnDriveToHeading(double before_mm, double heading_deg, double after_mm,
                                       double entry_mm_s, double maximum_rpm, double timeout_ms) {
  command result(action::rolling_to_heading, timeout_ms);
  result.before_mm = before_mm;
  result.angle_deg = heading_deg;
  result.after_mm = after_mm;
  result.entry_speed_mm_s = entry_mm_s;
  result.maximum_rpm = maximum_rpm;
  return result;
}
// 首段走完并进入转向的当拍发起抬臂动作，机构和底盘各自计时。
inline command DriveTurnDriveToHeadingWithLift(double before_mm, double heading_deg, double after_mm,
                                               double entry_mm_s, double maximum_rpm, double lift_deg,
                                               double lift_timeout_ms, double timeout_ms) {
  auto result = DriveTurnDriveToHeading(before_mm, heading_deg, after_mm, entry_mm_s, maximum_rpm, timeout_ms);
  result.mechanism_request = LiftTo(lift_deg, lift_timeout_ms).mechanism_request;
  result.mechanism_timeout_ms = lift_timeout_ms;
  return result;
}
// 先直行翻钩，再按中间绝对航向和最终位姿组成两个连续弯。两弯共用一个总预算。
inline command DriveTurnDriveToPose(double before_mm, double via_heading_deg, double x_mm, double y_mm,
                                    double final_heading_deg, double first_entry_mm_s, double entry_mm_s,
                                    double maximum_rpm, double timeout_ms) {
  command result(action::rolling_to_pose, timeout_ms);
  result.before_mm = before_mm;
  result.via_heading_deg = via_heading_deg;
  result.x_mm = x_mm;
  result.y_mm = y_mm;
  result.angle_deg = final_heading_deg;
  result.first_entry_mm_s = first_entry_mm_s;
  result.entry_speed_mm_s = entry_mm_s;
  result.maximum_rpm = maximum_rpm;
  return result;
}
// 从静止起步直接走一个移动弯，按目标点和绝对出口朝向接入末段直线。
inline command DriveTurnDriveToPose(double x_mm, double y_mm, double final_heading_deg,
                                    double entry_mm_s, double maximum_rpm, double timeout_ms) {
  command result(action::rolling_to_pose, timeout_ms);
  result.single_turn_to_pose = true;
  result.x_mm = x_mm;
  result.y_mm = y_mm;
  result.angle_deg = final_heading_deg;
  result.entry_speed_mm_s = entry_mm_s;
  result.maximum_rpm = maximum_rpm;
  return result;
}
inline command PushFor(double milliseconds, double volts, double timeout_ms) {
  command result(action::push, timeout_ms);
  result.duration_ms = milliseconds;
  result.volts = volts;
  return result;
}
// 车尾贴墙时同步下压，离墙后的前进距离和预紧时间分别限幅。
inline command PushForToggle(double milliseconds, double volts, double down_volts, double release_mm,
                             double preload_timeout_ms, double timeout_ms) {
  command result = PushFor(milliseconds, volts, timeout_ms);
  result.mechanism_request.kind = mechanism::operation::toggle_preload;
  result.mechanism_request.hold_zero = true;
  result.mechanism_request.volts = down_volts;
  result.trigger_mm = release_mm;
  result.mechanism_timeout_ms = preload_timeout_ms;
  return result;
}
}  // 路线动作命名空间

enum class route_result { idle, running, done, cancelled, error };
enum class point_phase { idle, facing, driving };

// 既有遥测编号保持；rolling=5独立于旧圆角corner=3。
enum class autonomous_motion { none, straight, turn, corner, push, rolling };

// 记录直行切入推靠时的同一拍数据，供低频回传读取。
struct push_handoff_info {
  unsigned push_step = 0;
  double time_ms = 0, remaining_mm = 0, left_rpm = 0, right_rpm = 0;
  bool stopped = false;
};
// 锁存推靠起止时的航向，避免 2 Hz 回传漏掉整段短推。
struct push_heading_info {
  unsigned step = 0;
  double before_deg = 0, after_deg = 0;
  bool finished = false;
};
// 锁存主循环中的短事件，低频串口读取时路线可能已执行到下一步。
struct placement_info {
  unsigned wait_step = 0;
  double target_deg = 0, elapsed_ms = 0;
  double actual_deg = 0, finished_ms = 0, open_delay_ms = -1;
  const char* result = nullptr;
};
struct approach_info {
  unsigned step = 0, starts = 0;
  bool powered = false, finished = false;
  int min_mV = 0, max_mV = 0;
  double peak_rpm = 0, peak_heading_deg = 0, elapsed_ms = 0;
  void Observe(unsigned current_step, double distance_mm, const drive::straight_info& drive,
               const drive::velocity_feedback& speed, bool done);
};
struct wall_info {
  const char* result = nullptr;
  unsigned step = 0;
  drive::pose before, candidate;  // 只有 OK 才将建议值写入里程计。
};
// 保留短时间内的多次故障，串口线程从原有快照中按序读取。
struct route_warning {
  unsigned step = 0;
  double time_ms = 0;
  const char* reason = nullptr;
};
struct autonomous_info {
  static constexpr unsigned warning_capacity = 8;
  route_warning warnings[warning_capacity];
  unsigned warning_count = 0;
  const route_warning& LastWarning() const {
    return warnings[(warning_count - 1) % warning_capacity];
  }
  wall_info wall;
  push_handoff_info handoff;
  push_heading_info push_heading;
  placement_info placement;
  approach_info approach;
  unsigned rolling_step = 0;
  mechanism::info mechanisms;
  bool active = false;
  bool finished = false;
  unsigned int run = 0;
  unsigned int step = 0;
  const char* status = "IDLE";
  double time_ms = 0;
  double elapsed_ms = -1;  // 路线结束时锁存耗时；尚未执行动作时为 -1。
  bool waiting = false;
  route_result result = route_result::idle;  // 0 未开始，1 运行，2 正常完成，3 取消，4 故障。
  drive::straight_info drive;
  drive::turn_info turn;
  drive::corner_info corner;
  drive::rolling_info rolling;
  drive::push_info push;
  autonomous_motion motion = autonomous_motion::none;
  int left_mV = 0, right_mV = 0;
};

// 比赛路线入口，只由主线程调用，不读取手柄，不创建电机写入线程。
class autonomous_program {
 public:
  // 独立诊断默认遇错停机；主程序的本地自动和场控自动共用继续策略。
  explicit autonomous_program(route::fault_policy policy = route::fault_policy::stop)
      : continue_route(policy == route::fault_policy::continue_route) {}
  void Configure(const drive::straight_config& value) {
    drive::turn_config turn;
    turn.pid = value.pid;
    turn.left_forward = value.left_forward;
    turn.right_forward = value.right_forward;
    turn.left_reverse = value.left_reverse;
    turn.right_reverse = value.right_reverse;
    Configure(value, turn);
  }
  void Configure(const drive::straight_config& value, const drive::turn_config& turn) {
    Rolling.Configure(value, turn, drive::corner_config());
    Chassis.Configure(value);
    Turning.Configure(turn);
    straight_settings = value;
    turn_settings = turn;
    Pushing.Configure(drive::push_config());
  }
  void Configure(const drive::straight_config& value, const drive::turn_config& turn,
                 const drive::corner_config& corner) {
    Configure(value, turn);
    Cornering.Configure(corner);
    Rolling.Configure(value, turn, corner);
  }
  void Update(bool permitted, const drive::straight_feedback& feedback, double now);
  // 主循环独占里程计。校正与下一段起步同拍完成，保留轮子和惯导的增量基准。
  void UpdateWithOdometry(bool permitted, const drive::straight_feedback& feedback, double now,
                          drive::odometry& odometry) {
    ObservePose(odometry.Info());
    Update(permitted, feedback, now);
    if (wall_corrected)
      odometry.SetPose(position.x_mm, position.y_mm, position.heading_deg);
  }
  bool BindMechanism(mechanism::channel channel, mechanism::controller& adapter) {
    return !info.active && Mechanisms.Bind(channel, adapter);
  }
  void ApplyMechanisms(manual::output& output, bool stopping_only = false) const {
    Mechanisms.Apply(output, stopping_only);
  }
  void ConfigurePoint(const drive::point_config& value) {
    point_settings = value;
  }
  void ObservePose(const drive::pose& value) {
    position = value;
  }  // 主循环传入，不跨线程取估计器。
  void CancelRoutine() {
    if (info.active)
      FinishRoutine("CANCEL", route_result::cancelled);
  }
  bool StartDriveStraight(double distance_mm, double maximum_rpm, double push_handoff_mm = 0) {
    if (!info.active || Busy())
      return false;
    info.motion = autonomous_motion::straight;
    auto settings = route_pace == route::pace::sprint ? config::SprintStraightControl(straight_settings, maximum_rpm)
                                                      : straight_settings;
    settings.motion.push_handoff_mm = push_handoff_mm;
    Chassis.Configure(settings);
    Chassis.Observe(frame, true, route_time);
    return Chassis.StartDriveStraight(distance_mm, maximum_rpm);
  }
  bool StartTurnRelative(double angle_deg, double maximum_rpm) {
    if (!info.active || Busy())
      return false;
    info.motion = autonomous_motion::turn;
    ConfigureRouteTurn();
    Turning.Observe(frame, true, route_time);
    return Turning.StartTurnRelative(angle_deg, maximum_rpm);
  }
  bool StartTurnToHeading(double heading_deg, double maximum_rpm) {
    if (!info.active || Busy())
      return false;
    info.motion = autonomous_motion::turn;
    ConfigureRouteTurn();
    Turning.Observe(frame, true, route_time);
    return Turning.StartTurnToHeading(heading_deg, maximum_rpm);
  }
  drive::straight_state DriveStraightState() const {
    return Chassis.Info().state;
  }
  bool StartDriveCorner(double before_mm, double angle_deg, double after_mm, double maximum_rpm) {
    if (!info.active || Busy())
      return false;
    info.motion = autonomous_motion::corner;
    return Cornering.StartDriveCorner(before_mm, angle_deg, after_mm, maximum_rpm);
  }
  drive::corner_state CornerState() const {
    return Cornering.Info().state;
  }
  void CancelCorner() {
    Cornering.CancelCorner();
    Publish();
  }
  bool StartRollingPath(const drive::rolling_leg* legs, unsigned count) {
    if (!info.active || Busy())
      return false;
    info.motion = autonomous_motion::rolling;
    return Rolling.StartPath(legs, count, route_pace == route::pace::sprint);
  }
  bool StartRollingDriveTurnDrive(double before_mm, double angle_deg, double after_mm, double maximum_rpm,
                                  double entry_mm_s, double timeout_ms) {
    if (!info.active || Busy())
      return false;
    info.motion = autonomous_motion::rolling;
    return Rolling.StartDriveTurnDrive(before_mm, angle_deg, after_mm, maximum_rpm, entry_mm_s, timeout_ms);
  }
  drive::rolling_state RollingState() const {
    return Rolling.Info().state;
  }
  void CancelRolling() {
    Rolling.Cancel();
    Publish();
  }
  bool StartPushFor(double milliseconds, double volts = route::DEFAULT_PUSH_VOLTS,
                    double moving_limit_rpm = 0) {
    if (!info.active || Busy())
      return false;
    info.motion = autonomous_motion::push;
    return Pushing.StartPushFor(milliseconds, volts, route_pace == route::pace::sprint, moving_limit_rpm);
  }
  drive::push_state PushState() const {
    return Pushing.Info().state;
  }
  drive::turn_state TurnState() const {
    return Turning.Info().state;
  }
  void CancelDriveStraight() {
    Chassis.CancelDriveStraight();
    Publish();
  }
  void CancelTurn() {
    Turning.CancelTurn();
    Publish();
  }
  const autonomous_info& Info() const {
    return info;
  }

 private:
  void RunRoutine();  // 只在 src/route.cpp 编排动作，同一份路线用于实车调试和比赛。
  void RunRoute(std::initializer_list<route::command> commands, route::pace pace = route::pace::normal);
  void ConfigureRouteTurn() {
    Turning.Configure(route_pace == route::pace::sprint ? config::SprintTurnControl(turn_settings)
                                                       : turn_settings);
  }
  void FinishRoutine() {
    FinishRoutine(info.warning_count ? "DONE WARN" : Mechanisms.Info().arm_timeouts ? "DONE ARM TO" : "DONE",
                  route_result::done);
  }
  void FinishRoutine(const char* status, route_result result = route_result::error) {
    info.elapsed_ms = info.active && route_started_at >= 0 && std::isfinite(route_time) && route_time >= route_started_at
                          ? route_time - route_started_at
                          : -1;
    CancelAll(result == route_result::done);
    point_stage = point_phase::idle;
    info.active = false;
    info.finished = true;
    info.status = status;
    info.waiting = false;
    info.result = result;
    Publish();  // 所有结束路径立即发布零输出，不等待下一次Update。
  }
  bool Busy() const {
    return Chassis.Info().state == drive::straight_state::running ||
           Turning.Info().state == drive::turn_state::running ||
           Cornering.Info().state == drive::corner_state::running ||
           Rolling.Info().state == drive::corner_state::running ||
           Pushing.Info().state == drive::push_state::running;
  }
  // 动作调度、终态读取和输出发布均使用info.motion这一个选择源。
  drive::motion_state ActiveState() const;
  const char* ActiveStatus() const;
  bool OwnershipValid() const;
  void Warn(unsigned step, const char* reason);
  void FailStep(const char* reason, route_result result = route_result::error);
  bool StartScheduled(mechanism::channel channel, const mechanism::request& request, double timeout_ms);
  void StopDrive();
  bool continue_route;
  bool clock_paused = false;
  unsigned mechanism_step[3] = {};
  void CancelAll(bool completed = false);  // 正常结束保留机构完成停止方式，取消则采用取消方式。
  bool FireMechanismTrigger();
  bool StartPoint(const route::command& command);
  bool StartRollingToPose(const route::command& command);
  bool PointPoseReady() const;
  void CorrectAtRearWall(const route::command& command);
  bool wall_corrected = false;
  double heading_offset_deg = 0;  // 从原始惯导航向换算到校正后的路线坐标。
  bool rolling_to_pose = false;
  double PointBearingError(const route::command& command) const;
  double PointTurnTolerance(double distance_mm) const;
  void Publish();
  drive::pose position;
  point_phase point_stage = point_phase::idle;
  unsigned point_realignments = 0;
  drive::point_config point_settings;
  drive::straight_config straight_settings;
  route::pace route_pace = route::pace::normal;
  drive::turn_config turn_settings;
  drive::straight_feedback frame;
  drive::straight_controller Chassis;
  drive::turn_controller Turning;
  drive::corner_controller Cornering;
  drive::rolling_controller Rolling;
  drive::push_controller Pushing;
  double preload_distance_deg = 0, wall_position_deg = 0;
  mechanism::scheduler Mechanisms;
  bool trigger_pending = false;
  route::command trigger_command{route::action::straight_trigger, 1};
  autonomous_info info;
  bool previously_permitted = false;
  bool waiting_ready = false;
  static constexpr double START_MOVING_RETRY_MS = 400;  // 仅限路线动作入口，毫秒。
  bool retrying_start = false;
  bool route_step_started = false;
  unsigned transfer_phase = 0, rolling_span = 1;
  double route_time = 0, route_started_at = -1, wait_started = 0, action_started_at = 0;
};
