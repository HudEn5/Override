#pragma once

#include "drive-corner.h"
#include "drive-turn.h"

namespace drive {
// 连续移动转向的独立快照；距离余量只针对当前直线段，不能当作全路线余量。
using rolling_state = motion_state;
struct rolling_info {
  speed_fault_info speed_fault;
  rolling_state state = rolling_state::idle;
  const char* status = "READY";
  int phase = 0;  // 0 空闲，1 进入直线，2 移动转向，3 后续直线，4 终点停稳。
  unsigned completed_turns = 0, total_turns = 0;
  unsigned bridged_samples = 0;
  unsigned deferred_positions = 0;
  double feedforward_only_ms = 0;
  bool goal_contact = false;
  double time_ms = 0, elapsed_ms = 0, distance_mm = 0, segment_remaining_mm = 0;
  double reference_deg = 0, angle_deg = 0, error_deg = 0, rate_deg_s = 0;
  double measured_entry_mm_s = 0, lateral_mm = 0;  // 最近一次入弯实测车心速度，以及相对当前直线的横向偏差。
  double exit_rate_deg_s = 0, peak_exit_error_deg = 0, last_10_mm_ms = 0;
  double center_rpm = 0, left_target_rpm = 0, right_target_rpm = 0;
  int left_mV = 0, right_mV = 0;
  velocity_loop_info velocity;
};

// 每项表示前直线、一次移动转向、后直线；相邻项的后/前直线相加。
struct rolling_leg {
  double before_mm = 0, angle_deg = 0, after_mm = 0;
  double maximum_rpm = 0, entry_mm_s = 0, timeout_ms = 0;
  bool stop_at_goal = false;
  double goal_sprint_ms = 0;
};
constexpr unsigned MAX_ROLLING_TURNS = 16;

// 通用连续路线：一次拥有全部转角，保持速度环状态，仅整条路线终点停稳。
class rolling_controller {
 public:
  void Configure(const straight_config& s, const turn_config& t, const corner_config& c) {
    straight = s;
    turn = t;
    config = c;
    Velocity.ConfigureForward(s.left_forward, s.right_forward);
    Velocity.ConfigureReverse(s.left_reverse, s.right_reverse);
    Velocity.ConfigurePID(c.pid);
    info = rolling_info();
  }
  double HeadingTolerance() const {
    return config.angle_tolerance_deg;
  }
  const rolling_info& Info() const {
    return info;
  }
  unsigned TimedLeg() const {
    return timed_leg;
  }
  void Observe(const straight_feedback& f, bool permission, double time) {
    // 只有一帧差分转速跳变时沿用上次测速，保持原序号，速度环不会重复积分。
    const auto previous = frame.velocity;
    const bool bridge = permission && !InGoalSprint() && CanBridgeSpike(f, time);
    frame = f;
    if (bridge) {
      frame.velocity = previous;
      if (!bridging)
        ++info.bridged_samples;
    }
    bridging = bridge;
    allowed = permission;
    now = time;
    Velocity.Observe(frame.velocity, time);
  }
  bool StartDriveTurnDrive(double before_mm, double angle_deg, double after_mm, double maximum_rpm,
                           double entry_mm_s, double timeout_ms) {
    rolling_leg leg;
    leg.before_mm = before_mm;
    leg.angle_deg = angle_deg;
    leg.after_mm = after_mm;
    leg.maximum_rpm = maximum_rpm;
    leg.entry_mm_s = entry_mm_s;
    leg.timeout_ms = timeout_ms;
    return StartPath(&leg, 1);
  }
  bool StartPath(const rolling_leg* legs, unsigned count, bool sprint = false, bool protect_first = false,
                 double exit_line_offset_mm = 0) {
    if (info.state == rolling_state::running)
      return false;
    info = rolling_info();
    goal_since = goal_yaw_since = -1;
    pending_position_ms = 0;
    bridging = false;
    if (!std::isfinite(exit_line_offset_mm) || !legs || count == 0 || count > MAX_ROLLING_TURNS ||
        !Positive(straight.motion.wheel_diameter_mm) ||
        !Positive(straight.motion.motor_revs_per_wheel_rev) || !Positive(turn.track_width_mm) ||
        !Positive(turn.angular_acceleration_deg_s2) || !Positive(turn.angular_deceleration_deg_s2) ||
        !Positive(straight.motion.acceleration_rpm_s) || !Positive(straight.motion.deceleration_rpm_s) ||
        !Positive(config.position_tolerance_mm) || !Positive(config.angle_tolerance_deg) ||
        !Positive(config.wheel_tolerance_rpm) || !Positive(config.rate_tolerance_deg_s) ||
        !Positive(config.timeout_ms) || !Positive(config.max_update_ms) || !std::isfinite(config.settle_ms) ||
        config.settle_ms < 0)
      return Fail("ROLL CONFIG");
    const double nonnegative[] = {turn.kP,
                                  turn.kD,
                                  turn.profile_finish_kP,
                                  turn.minimum_finish_rpm,
                                  turn.minimum_rate_deg_s,
                                  turn.rate_filter_ms,
                                  config.exit_heading_kP,
                                  config.exit_heading_kD,
                                  config.braking_delay_ms,
                                  config.finish_kP};
    for (double value : nonnegative)
      if (!std::isfinite(value) || value < 0)
        return Fail("ROLL CONFIG");
    if (!Positive(config.finish_min_rpm) || !Positive(config.finish_max_rpm) ||
        config.finish_max_rpm < config.finish_min_rpm || !Positive(config.correction_fraction) ||
        !Positive(config.max_heading_error_deg))
      return Fail("ROLL CONFIG");
    mm_s_per_rpm = PI * straight.motion.wheel_diameter_mm / (60 * straight.motion.motor_revs_per_wheel_rev);
    deg_s_per_rpm = 6 * straight.motion.wheel_diameter_mm / straight.motion.motor_revs_per_wheel_rev /
                    turn.track_width_mm;
    if (!Positive(mm_s_per_rpm) || !Positive(deg_s_per_rpm))
      return Fail("ROLL CONFIG");
    follow_vertices = sprint;
    full_first_line = protect_first;
    exit_line_offset = exit_line_offset_mm;
    // 单弯独立规划入弯减速和末端停车。
    const bool pickup_turn = sprint && protect_first && count == 1;
    braking_delay_s = pickup_turn ? .08 : sprint ? .10 : config.braking_delay_ms / 1000;
    // 冲刺档只提高直线斜率，保留实测入弯速度与角速度限制。
    accel = sprint ? 1400 : straight.motion.acceleration_rpm_s;
    decel = pickup_turn ? 750 : sprint ? 550 : straight.motion.deceleration_rpm_s;
    turn_count = count;
    for (unsigned i = 0; i < count; ++i) {
      const auto& leg = legs[i];
      if (!std::isfinite(leg.goal_sprint_ms) || leg.goal_sprint_ms < 0 ||
          (leg.goal_sprint_ms > 0 && !(pickup_turn && leg.stop_at_goal)))
        return Fail("ROLL CONFIG");
      if (!std::isfinite(leg.before_mm) || (leg.before_mm < 0 && !pickup_turn) || !std::isfinite(leg.after_mm) ||
          leg.after_mm < 0 || (!Positive(std::fabs(leg.angle_deg)) && !(protect_first && i == 0 && leg.angle_deg == 0)) || std::fabs(leg.angle_deg) > 180 ||
          !Positive(leg.maximum_rpm) || leg.maximum_rpm > 600 || !Positive(leg.entry_mm_s) ||
          !Positive(leg.timeout_ms))
        return Fail("ROLL CONFIG");
      path[i] = leg;
    }
    // 先检查整条路线；最后必须有足够距离刹停，不能在开跑后才发现后续非法参数。
    if (path[count - 1].after_mm <= config.position_tolerance_mm)
      return Fail("ROLL END DIST");
    for (unsigned i = 0; i < count; ++i) {
      entries[i] = path[i].entry_mm_s / mm_s_per_rpm;
      if (!Positive(entries[i]) || entries[i] >= TurnMaximum(i) || !std::isfinite(LineDistance(i)))
        return Fail("ROLL CONFIG");
    }
    // 从终点向前传播减速预算；短中间直线会提前压低前一个弯速。
    for (unsigned end = count; end > 0; --end) {
      const unsigned i = end - 1;
      const double next = i + 1 < count ? entries[i + 1] : 0;
      const double distance = std::max(0., LineDistance(i + 1) - config.position_tolerance_mm);
      const double delay = braking_delay_s;
      const double bound =
          std::sqrt(decel * decel * delay * delay + next * next + 2 * decel * distance / mm_s_per_rpm) -
          decel * delay;
      entries[i] = std::min(entries[i], std::max(next, bound));
      if (!Positive(entries[i]))
        return Fail("ROLL END DIST");
    }
    // 正向传播加速预算，避免短段末端突然抬高下一弯的前进目标。
    for (unsigned i = 1; i < count; ++i)
      entries[i] = std::min(
          entries[i], std::sqrt(entries[i - 1] * entries[i - 1] +
                                2 * accel * LineDistance(i) / mm_s_per_rpm));
    for (unsigned i = 0; i < count; ++i) {
      const auto profile =
          motion::trapezoid_profile(path[i].angle_deg, (TurnMaximum(i) - entries[i]) * deg_s_per_rpm,
                                    turn.angular_acceleration_deg_s2, turn.angular_deceleration_deg_s2);
      if (!profile.Valid())
        return Fail("ROLL CONFIG");
      // 按弯内行程估计两侧切去的长度。短共用直线给相邻两弯各留一半。
      const double half_cos = std::cos(std::fabs(path[i].angle_deg) * PI / 360);
      const double space = std::min(std::fabs(LineDistance(i)) / (i ? 2 : 1),
                                    LineDistance(i + 1) / (i + 1 < count ? 2 : 1));
      leads[i] = sprint ? std::min(space, entries[i] * mm_s_per_rpm * profile.Duration() /
                                           (2 * std::max(.01, half_cos))) : 0;
    }
    if (full_first_line) leads[0] = 0;  // 车尾钩走完整段直线后才允许起转。
    if (!Check())
      return false;
    if (!std::isfinite(Position()))
      return Fail("POSITION ERR");
    if (!frame.stopped || std::fabs(frame.velocity.left_rpm) > config.wheel_tolerance_rpm ||
        std::fabs(frame.velocity.right_rpm) > config.wheel_tolerance_rpm)
      return Fail("MOVING");
    info.state = rolling_state::running;
    info.status = "ROLL IN";
    info.phase = 1;
    initial_heading = previous_angle = frame.heading_deg;
    info.angle_deg = info.reference_deg = initial_heading;
    origin = phase_origin = previous_position = Position();
    completed_heading = initial_heading;
    previous_time = started_at = section_started = now;
    settled_since = -1;
    turns = timed_leg = 0;
    leg_started_at = now;
    info.total_turns = turn_count;
    turning = false;
    along = lateral = 0;
    center = yaw = 0;
    segment = LineDistance(0);
    max_rpm = LineMaximum(0);
    entry = entries[0];
    Velocity.ResetControl();
    return true;
  }

 public:
  void Update() {
    if (info.state != rolling_state::running || !Check())
      return;
    const double dt_ms = now - previous_time;
    if (dt_ms < 0 || dt_ms > config.max_update_ms) {
      Fail("CLOCK ERR");
      return;
    }
    if (dt_ms == 0)
      return;
    const bool sprint = InGoalSprint();
    const double dt = dt_ms / 1000;
    double position = Position();
    if (!std::isfinite(position)) {
      Fail("POSITION ERR");
      return;
    }
    // 中场末段遇到单拍跳变，保留上次可信位置，下一拍按累计时间和累计位移复核。
    const double window_ms = dt_ms + pending_position_ms;
    if (std::fabs(position - previous_position) > 720 * mm_s_per_rpm * window_ms / 1000 + 1) {
      if (!sprint || window_ms >= 60) {
        Fail("POSITION JUMP");
        return;
      }
      ++info.deferred_positions;
      pending_position_ms = window_ms;
      position = previous_position;
    } else {
      pending_position_ms = 0;
    }
    info.time_ms = now;
    info.elapsed_ms = now - started_at;
    info.distance_mm = position - origin;
    info.angle_deg = frame.heading_deg;
    info.rate_deg_s +=
        dt_ms / (turn.rate_filter_ms + dt_ms) * ((frame.heading_deg - previous_angle) / dt - info.rate_deg_s);
    if (follow_vertices) {
      // 在当前名义直线的坐标系内积分，弯内车心的位移也计入下一段。
      const double mid = ((frame.heading_deg + previous_angle) / 2 - completed_heading) * PI / 180;
      along += (position - previous_position) * std::cos(mid);
      lateral += (position - previous_position) * std::sin(mid);
    }
    info.lateral_mm = lateral;
    previous_time = now;
    previous_position = position;
    previous_angle = frame.heading_deg;
    if (!CheckDeadline(position))
      return;
    if (now - section_started >= config.timeout_ms) {
      Fail("TIMEOUT");
      return;
    }
    if (!turning && turns < turn_count)
      entry = entries[turns];
    const double actual_center = sprint && !Velocity.Fresh(now) ? center :
                                 (frame.velocity.left_rpm + frame.velocity.right_rpm) / 2;
    const double direction = segment < 0 ? -1. : 1.;
    const double remaining = direction * (segment - (follow_vertices ? along : position - phase_origin)) -
                             (turns < turn_count ? leads[turns] : 0);
    info.segment_remaining_mm = remaining;
    // 入角既看剩余距离，也检查实际前进速度；不带着高速直接启动角速度规划。
    if (!turning && turns < turn_count && remaining <= (full_first_line && turns == 0 ? 0. : config.position_tolerance_mm) &&
        std::fabs(actual_center) <= entry * 1.15) {
      // 提前切入下一弯时，名义交点可能还在车前；下一弯必须计入自己的超时预算。
      if (follow_vertices && timed_leg < turns) {
        timed_leg = turns;
        leg_started_at = now;
      }
      info.measured_entry_mm_s = actual_center * mm_s_per_rpm;
      turning = true;
      turn_started = now;
      max_rpm = TurnMaximum(turns);
      Profile = motion::trapezoid_profile(path[turns].angle_deg, (max_rpm - entry) * deg_s_per_rpm,
                                          turn.angular_acceleration_deg_s2, turn.angular_deceleration_deg_s2);
    }
    // 倒车换向只允许单弯，转向时车心同时从负速切到正速，需给旋转留出制动余量。
    const bool reverse_entry = path[0].before_mm < 0;
    const bool midfield = path[turn_count - 1].stop_at_goal;
    const double exit_rate = std::max(config.rate_tolerance_deg_s,
                                      midfield ? std::min(30., turn.minimum_rate_deg_s) : turn.minimum_rate_deg_s);
    double request = 0, yaw_request = 0;
    if (turning) {
      const double elapsed = (now - turn_started) / 1000;
      const auto reference = Profile.Sample(elapsed);
      const bool profile_done = elapsed >= Profile.Duration();
      info.reference_deg = completed_heading + reference.position;
      info.error_deg = info.reference_deg - frame.heading_deg;
      const double final_error = completed_heading + path[turns].angle_deg - frame.heading_deg;
      info.phase = 2;
      info.status = "ROLL TURN";
      request = entry;
      const double damping = reverse_entry && profile_done ? config.exit_heading_kD : turn.kD;
      yaw_request = reference.velocity / deg_s_per_rpm +
                    (profile_done ? turn.profile_finish_kP : turn.kP) * info.error_deg +
                    damping * (reference.velocity - info.rate_deg_s);
      const bool yaw_ready = !reverse_entry || std::fabs(info.rate_deg_s) <= exit_rate;
      if (reverse_entry && yaw_request * final_error > 0) {
        // 转弯时车心继续向前，角速度制动预留 40 ms。
        const double deceleration = turn.angular_deceleration_deg_s2;
        const double delay = deceleration * .04;
        const double cap = std::sqrt(delay * delay + 2 * deceleration * std::fabs(final_error)) - delay;
        yaw_request = std::copysign(std::min(std::fabs(yaw_request), cap / deg_s_per_rpm), final_error);
      }
      if (profile_done && yaw_ready && std::fabs(final_error) > config.angle_tolerance_deg &&
          std::fabs(yaw_request) < turn.minimum_finish_rpm)
        yaw_request = std::copysign(turn.minimum_finish_rpm, final_error);
      if (profile_done && yaw_ready && std::fabs(final_error) <= config.angle_tolerance_deg) {
        if (follow_vertices) {
          const double angle = path[turns].angle_deg * PI / 180;
          const double dx = along - segment;
          along = dx * std::cos(angle) + lateral * std::sin(angle);
          lateral = -dx * std::sin(angle) + lateral * std::cos(angle);
          if (turns + 1 == turn_count)
            lateral += exit_line_offset;  // 横偏相对于穿过目标点的出口直线。
          info.lateral_mm = lateral;
        }
        completed_heading += path[turns].angle_deg;
        info.exit_rate_deg_s = info.rate_deg_s;
        info.peak_exit_error_deg = 0;
        ++turns;
        info.completed_turns = turns;
        turning = false;
        phase_origin = position;
        segment = LineDistance(turns);
        section_started = now;
        if (!CheckDeadline(position))
          return;
      }
    } else {
      max_rpm = LineMaximum(turns);
      entry = turns < turn_count ? entries[turns] : 0;
      info.reference_deg = completed_heading;
      info.error_deg = info.reference_deg - frame.heading_deg;
      info.phase = turns == 0 ? 1 : 3;
      info.status = "ROLL STR";
      const double exit = turns == turn_count ? 0 : entry;
      const double budget =
          std::max(0., remaining - std::max(0., std::fabs(actual_center) - (follow_vertices ? exit : 0.)) * mm_s_per_rpm * braking_delay_s);
      request = direction * std::min(
          max_rpm, std::sqrt(exit * exit + 2 * decel * budget / mm_s_per_rpm));
      if (follow_vertices && remaining > 0) {
        // 换向出弯后逐渐引入纠偏。高速看远，剩余距离变短时恢复近距离跟踪。
        const bool exiting = reverse_entry && turns > 0;
        const double preview = std::min(remaining * .12, std::fabs(actual_center) * mm_s_per_rpm * .25);
        const double lookahead = exiting ? std::max(85., preview) : 85.;
        const double blend = exiting ? std::min(1., (now - section_started) / 200.) : 1.;
        const double correction = blend * std::atan2(lateral, lookahead) * 180 / PI;
        // 中场刚出弯时优先稳住原航向，前 200 ms 横向修正最多 2°，随后 200 ms 恢复。
        const double limit = midfield && exiting
            ? std::max(2., std::min(10., 2. + (now - section_started - 200.) * .04)) : 10.;
        info.reference_deg -= direction * std::min(1., remaining / 55.) * std::max(-limit, std::min(limit, correction));
        info.error_deg = info.reference_deg - frame.heading_deg;
      }
      yaw_request = config.exit_heading_kP * info.error_deg - config.exit_heading_kD * info.rate_deg_s;
      if (turns > 0 && now - section_started <= 500)
        info.peak_exit_error_deg = std::max(info.peak_exit_error_deg, std::fabs(info.error_deg));
      if (turns == turn_count && std::fabs(remaining) <= 10.)
        info.last_10_mm_ms += dt_ms;
      if (!sprint && std::fabs(info.error_deg) > config.max_heading_error_deg) {
        Fail("HEADING ERR");
        return;
      }
      const double final_error = completed_heading - frame.heading_deg;
      if (sprint) {
        // 只看出弯后的固定航向，避免横向纠偏改变判据。短暂偏航允许自行恢复。
        if (std::fabs(final_error) <= 20.)
          goal_yaw_since = -1;
        else if (goal_yaw_since < 0)
          goal_yaw_since = now;
        else if (now - goal_yaw_since >= 100.) {
          Fail("GOAL YAW");
          return;
        }
      }
      if (midfield && turns == turn_count && !pending_position_ms && GoalBlocked(position)) {
        info.goal_contact = true;
        info.state = rolling_state::done;
        info.status = "GOAL STOP";
        Stop();
        return;
      }
      // 能沿末段继续靠近时，按二维误差进入停车窗口；已到纵向目标仍横偏则停车报错。
      const bool can_stop = !follow_vertices || std::hypot(remaining, lateral) <= config.position_tolerance_mm ||
                            std::fabs(remaining) <= 1.;
      const bool at_end = turns == turn_count && std::fabs(remaining) <= config.position_tolerance_mm && can_stop;
      if (sprint) {
        info.status = "GOAL RUN";
        if (remaining <= 0) {
          info.state = rolling_state::done;
          info.status = "DONE";
          Stop();
          return;
        }
        if (now - section_started >= path[0].goal_sprint_ms) {
          Fail("GOAL TIME");
          return;
        }
        // 保留航向修正和末端减速，取消精确停车、回调、原地补角。
        request = std::max(request, std::min(100., max_rpm));
      } else if (full_first_line && at_end && std::hypot(remaining, lateral) <= config.position_tolerance_mm &&
          std::fabs(final_error) > config.angle_tolerance_deg) {
        // 停车窗口内先收准绝对朝向，原命令的超时继续生效。
        info.phase = 4;
        info.status = "END ALIGN";
        info.reference_deg = completed_heading;
        info.error_deg = final_error;
        request = 0;
        yaw_request = turn.profile_finish_kP * final_error - turn.kD * info.rate_deg_s;
      } else if (at_end) {
        info.phase = 4;
        info.status = "SETTLE";
        Stop();
        if (!follow_vertices && std::fabs(info.error_deg) > config.angle_tolerance_deg) {
          Fail("END HEADING");
          return;
        }
        if (std::fabs(frame.velocity.left_rpm) <= config.wheel_tolerance_rpm &&
            std::fabs(frame.velocity.right_rpm) <= config.wheel_tolerance_rpm &&
            std::fabs(info.rate_deg_s) <= config.rate_tolerance_deg_s) {
          if (follow_vertices && std::hypot(remaining, lateral) > config.position_tolerance_mm) {
            Fail("END POINT");
            return;
          }
          if (follow_vertices && std::fabs(completed_heading - frame.heading_deg) > config.angle_tolerance_deg) {
            Fail("END HEADING");
            return;
          }
          if (settled_since < 0)
            settled_since = now;
          if (now - settled_since >= (follow_vertices ? std::min(40., config.settle_ms) : config.settle_ms)) {
            info.state = rolling_state::done;
            info.status = "DONE";
          }
        } else
          settled_since = -1;
        return;
      } else if (follow_vertices && turns == turn_count) {
        // 按剩余距离连续收速；保留最小有效输出，越过目标仍可反向修正。
        const double brake_cap = remaining >= 0 ? request : std::min(config.finish_max_rpm,
            std::sqrt(2 * decel * std::fabs(remaining) / mm_s_per_rpm));
        const double speed = std::min(brake_cap, std::fabs(remaining) * 2.5);
        request = std::copysign(std::min(max_rpm, std::max(config.finish_min_rpm, speed)), remaining);
      } else if (turns == turn_count && remaining < 50)
        request =
            std::copysign(std::max(config.finish_min_rpm,
                                   std::min(config.finish_max_rpm, std::fabs(remaining) * config.finish_kP)),
                          remaining);
    }
    settled_since = -1;
    info.segment_remaining_mm = turns == turn_count && !turning ? remaining : std::max(0., remaining);
    if (!std::isfinite(yaw_request) || !std::isfinite(request)) {
      Fail("ROLL CONFIG");
      return;
    }
    double acceleration = accel;
    if (reverse_entry && info.phase == 3) {
      // 转速仍高时平缓提速，保留减速能力和直线最高转速。
      const double rate = info.rate_deg_s / exit_rate;
      acceleration /= 1. + rate * rate;
    }
    center = motion::LimitVelocity(center, request, acceleration, decel, dt);
    yaw = motion::LimitVelocity(yaw, yaw_request, turn.angular_acceleration_deg_s2 / deg_s_per_rpm,
                                turn.angular_deceleration_deg_s2 / deg_s_per_rpm, dt);
    if (sprint)
      yaw = std::max(-center * .5, std::min(center * .5, yaw));
    const double left = center - yaw, right = center + yaw;
    const double scale = std::max(1., std::max(std::fabs(left), std::fabs(right)) / max_rpm);
    info.left_target_rpm = left / scale;
    info.right_target_rpm = right / scale;
    info.center_rpm = (info.left_target_rpm + info.right_target_rpm) / 2;
    if (!Velocity.Feedforward(info.left_target_rpm, info.right_target_rpm, info.left_mV, info.right_mV)) {
      SpeedFault("FF");
      return;
    }
    if (!Velocity.ApplyPID(info.left_target_rpm, info.right_target_rpm, frame.velocity, now, info.left_mV,
                           info.right_mV, config.correction_fraction)) {
      if (!sprint) {
        SpeedFault("PID");
        return;
      }
      // 本拍仅使用上面算出的前馈电压。清空旧补偿，有效测速恢复后重新闭环。
      info.feedforward_only_ms += dt_ms;
      Velocity.ResetControl();
    }
    info.velocity = Velocity.Info();
  }
  void Cancel() {
    if (info.state == rolling_state::running) {
      info.state = rolling_state::cancelled;
      info.status = "CANCEL";
    }
    Stop();
  }
  void Reset() {
    Cancel();
    info = rolling_info();
  }

 private:
  bool InGoalSprint() const {
    return info.state == rolling_state::running && turn_count == 1 && turns == turn_count &&
           path[0].goal_sprint_ms > 0;
  }
  static constexpr double PI = 3.14159265358979323846;
  static bool Positive(double x) {
    return std::isfinite(x) && x > 0;
  }
  // 仅高速前进时容许紧随有效样本的单次尖峰。缺位置、连续跳变及过期照常停车。
  bool CanBridgeSpike(const straight_feedback& f, double time) const {
    const auto& prev = frame.velocity;
    const auto& q = f.quality;
    if (info.state != rolling_state::running || info.phase != 3 || f.velocity.valid ||
        !prev.Valid() || !Velocity.Fresh(time, 45) || f.velocity.sequence != prev.sequence + 1 ||
        !(f.velocity.time_ms > prev.time_ms && f.velocity.time_ms - prev.time_ms <= 30) ||
        !(q.dt_ms >= 10 && q.dt_ms <= 30) || q.left.position_pair_mask != 15 || q.right.position_pair_mask != 15 ||
        !(q.left.jump_mask || q.right.jump_mask) || prev.left_rpm < 300 || prev.right_rpm < 300)
      return false;
    for (int i = 0; i < 4; ++i)
      if (!(q.left.raw_rpm[i] > 0 && q.left.raw_rpm[i] <= 900 &&
            q.right.raw_rpm[i] > 0 && q.right.raw_rpm[i] <= 900))
        return false;
    return true;
  }
  // 只在显式指定的末段检查。仍在给前进电压而车心和朝向几乎不动，判为顶住。
  bool GoalBlocked(double position) {
    if (info.center_rpm < 0 || std::max(info.left_mV, info.right_mV) < 700 || now - section_started < 80) {
      goal_since = -1;
      return false;
    }
    if (goal_since < 0 || std::fabs(position - goal_position) > 1.5 ||
        std::fabs(frame.heading_deg - goal_heading) > 1.) {
      goal_since = now;
      goal_position = position;
      goal_heading = frame.heading_deg;
    }
    return now - goal_since >= 120;
  }
  bool CheckDeadline(double position) {
    // 相邻项共享直段；走完上一项after才开始下一项before的预算。
    // 必须先检查旧项期限，迟到不能通过推进计时项绕过超时。
    if (now - leg_started_at >= path[timed_leg].timeout_ms)
      return Fail("TIMEOUT");
    const double progress = follow_vertices ? along : position - phase_origin;
    while (timed_leg + 1 < turn_count && turns > timed_leg &&
           progress >= std::max(0., path[timed_leg].after_mm - config.position_tolerance_mm)) {
      ++timed_leg;
      leg_started_at = now;
    }
    return true;
  }
  double LineDistance(unsigned index) const {
    if (index == 0)
      return path[0].before_mm;
    return path[index - 1].after_mm + (index < turn_count ? path[index].before_mm : 0);
  }
  double LineMaximum(unsigned index) const {
    if (index == 0)
      return path[0].maximum_rpm;
    return index == turn_count ? path[index - 1].maximum_rpm
                               : std::min(path[index - 1].maximum_rpm, path[index].maximum_rpm);
  }
  double TurnMaximum(unsigned index) const {
    return index + 1 == turn_count ? path[index].maximum_rpm
                                   : std::min(path[index].maximum_rpm, path[index + 1].maximum_rpm);
  }
  double Position() const {
    return (frame.position.left_deg / 2 + frame.position.right_deg / 2) * mm_s_per_rpm / 6;
  }
  bool Check() {
    if (!allowed)
      return Fail("DISABLED");
    if (!std::isfinite(now) || now < 0)
      return Fail("CLOCK ERR");
    if (!frame.motors_online)
      return Fail("MOTOR OFF");
    if (!frame.inertial_ready || !std::isfinite(frame.heading_deg))
      return Fail("IMU WAIT");
    if (!frame.position.valid || !std::isfinite(frame.position.left_deg) ||
        !std::isfinite(frame.position.right_deg))
      return Fail("POSITION ERR");
    if (!InGoalSprint() && !Velocity.Fresh(now))
      return SpeedFault(frame.velocity.Valid() ? "STALE" : "INVALID");
    return true;
  }
  bool SpeedFault(const char* reason) {
    info.speed_fault.Capture(frame, reason);
    return Fail("SPEED ERR");
  }
  void Stop() {
    info.left_mV = info.right_mV = 0;
    info.left_target_rpm = info.right_target_rpm = info.center_rpm = 0;
    center = yaw = 0;
    Velocity.ResetControl();
    info.velocity = Velocity.Info();
  }
  bool Fail(const char* s) {
    info.state = rolling_state::error;
    info.status = s;
    Stop();
    return false;
  }
  straight_config straight;
  turn_config turn;
  corner_config config;
  straight_feedback frame;
  rolling_info info;
  velocity_control Velocity;
  motion::trapezoid_profile Profile{0, 1, 1, 1};
  bool allowed = false, turning = false, follow_vertices = false, full_first_line = false;
  bool bridging = false;
  double goal_since = -1, goal_yaw_since = -1, goal_position = 0, goal_heading = 0;
  double pending_position_ms = 0;
  double accel = 0, decel = 0, braking_delay_s = 0, along = 0, lateral = 0;
  double exit_line_offset = 0;
  std::array<double, MAX_ROLLING_TURNS> leads;
  std::array<rolling_leg, MAX_ROLLING_TURNS> path;
  std::array<double, MAX_ROLLING_TURNS> entries;
  unsigned turns = 0, turn_count = 0, timed_leg = 0;
  double now = 0, previous_time = 0, started_at = 0, previous_angle = 0, previous_position = 0, origin = 0;
  double mm_s_per_rpm = 0, deg_s_per_rpm = 0, max_rpm = 0, entry = 0, segment = 0, phase_origin = 0;
  double completed_heading = 0, section_started = 0, leg_started_at = 0;
  double initial_heading = 0, turn_started = 0, center = 0, yaw = 0, settled_since = -1;
};

}  // 连续移动转向命名空间
