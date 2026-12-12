#include "autonomous.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <limits>

static double entry_mm_s = 150;
static double goal_sprint_ms = 0;
static bool followup = false;
static int route_mode = 0;
static double start_x = -62, start_y = 82;
static double turn_deg = 90;
static bool corrupt_owner = false;
static int invalid_leg = 0;
void autonomous_program::RunRoutine() {
  using namespace route;
  if (route_mode == 18 || route_mode == 19) {
    auto midfield = DriveTurnDriveToHeading(-230, -78, 1400, 150, 600, 14000);
    midfield.stop_at_goal = route_mode == 18;
    midfield.goal_sprint_ms = goal_sprint_ms;
    RunRoute({midfield}, pace::sprint);
  } else if (route_mode == 17)
    RunRoute({DriveTurnDriveToHeading(-300, 77, 600, 150, 400, 10000)}, pace::sprint);
  else if (route_mode == 16)
    RunRoute({DriveTurnDriveToPose(893, 265, 77, 100, 400, 10000)}, pace::sprint);
  else if (route_mode == 15)
    RunRoute({DriveTurnDriveToPose(120, -35, 736, -350, -5, 150, 300, 350, 13000)}, pace::sprint);
  else if (route_mode == 14)
    RunRoute({DriveTurnDrive(565.3, 30, 270, turn_mode::rolling, 300, 350, 13000)}, pace::sprint);
  else if (route_mode == 11 || route_mode == 12)
    RunRoute({DriveTurnDrive(100, 30, 100, turn_mode::rolling, 100, 100, route_mode == 12 ? 100 : 100000),
              DriveTurnDrive(0, -30, 100, turn_mode::rolling, 100, 100, 100)});
  else if (route_mode == 13)
    RunRoute({DriveTurnDrive(0, 30, 2000, turn_mode::rolling, 100, 100, 2500)});
  else if (route_mode == 8 || route_mode == 9) {
    const auto c = DriveTurnDrive(0, 30, 100, turn_mode::rolling, 100, 100, 100000);
    if (route_mode == 8)
      RunRoute({c, c, c, c, c, c, c, c, c, c, c, c, c, c, c, c, c});
    else
      RunRoute({c, c, c, c, c, c, c, c, c, c, c, c, c, c, c, c});
  } else if (route_mode == 10)
    RunRoute({DriveTurnDrive(100, 90, 200, turn_mode::rolling, 150, 540, 100000),
              DriveTurnDrive(100, -90, 300, turn_mode::rolling, 150, 540, 100000)});
  else if (route_mode == 3)
    RunRoute({DriveTurnDrive(120, 30, 120, turn_mode::rolling, 150, 100, 100000),
              DriveCorner(100, -30, 100, 100, 100000), Turn(90, 100, 100000),
              DriveTurnDrive(120, -90, 120, turn_mode::rolling, 150, 100, 100000),
              DriveStraight(100, 100, 100000)});
  else if (route_mode == 4)
    RunRoute({DriveTurnDrive(300, 30, 200, turn_mode::rolling, 150, 540, 100000),
              DriveTurnDrive(0, -120, 200, turn_mode::rolling, 150, 540, 100000),
              DriveTurnDrive(0, 150, 300, turn_mode::rolling, 150, 540, 100000)});
  else if (route_mode == 5)
    RunRoute({DriveTurnDrive(300, 90, 20, turn_mode::rolling, 200, 200, 100000),
              DriveTurnDrive(0, -30, 20, turn_mode::rolling, 100, 100, 100000),
              DriveTurnDrive(0, -60, 300, turn_mode::rolling, 180, 540, 100000)});
  else if (route_mode == 6)
    RunRoute({DriveTurnDrive(150, 90, 150, turn_mode::rolling, 150, 540, 100000), Wait(80, 100000),
              DriveTurnDrive(0, -90, 150, turn_mode::rolling, 150, 540, 100000),
              DriveTurnDrive(0, 30, 150, turn_mode::rolling, 150, 540, 100000)});
  else if (route_mode == 7)
    RunRoute({DriveTurnDrive(0, 30, 0, turn_mode::rolling, 150, 540, 100000),
              DriveTurnDrive(0, -30, 200, turn_mode::rolling, 150, 540, 100000)});
  else if (route_mode != 0)
    RunRoute({DriveTurnDrive(500, turn_deg, 500, route_mode == 1 ? turn_mode::stop : turn_mode::rolling, 150,
                             540, 100000)});
  else if (followup)
    RunRoute({DriveTurnDrive(250, 90, 500, turn_mode::rolling, entry_mm_s, 540, 100000),
              DriveTurnDrive(0, 90, 500, turn_mode::rolling, entry_mm_s, 540, 100000),
              DriveTurnDrive(0, 90, 500, turn_mode::rolling, entry_mm_s, 540, 100000),
              DriveTurnDrive(0, 90, 250, turn_mode::rolling, entry_mm_s, 540, 100000),
              DriveStraight(100, 100, 100000)});
  else
    RunRoute({DriveTurnDrive(250, 90, 500, turn_mode::rolling, entry_mm_s, 540, 100000),
              DriveTurnDrive(0, invalid_leg == 12 ? std::numeric_limits<double>::quiet_NaN() : 90,
                             invalid_leg == 13 ? -1 : 500, turn_mode::rolling,
                             invalid_leg == 14 ? 2000 : entry_mm_s, 540,
                             invalid_leg == 17   ? 0
                             : invalid_leg == 18 ? std::numeric_limits<double>::quiet_NaN()
                                                 : 100000),
              DriveTurnDrive(0, 90, 500, turn_mode::rolling, entry_mm_s, 540, 100000),
              DriveTurnDrive(0, 90,
                             invalid_leg == 15   ? 0
                             : invalid_leg == 16 ? 5
                                                 : 250,
                             turn_mode::rolling, entry_mm_s, 540, 100000)});
  // 故意制造动作标记错误，验证运行时会拒绝错误的控制器归属。
  if (corrupt_owner && RollingState() == drive::rolling_state::running)
    info.motion = autonomous_motion::corner;
}
void Run(double response, double right_response, int fault = 0) {
  followup = fault == 8;
  corrupt_owner = fault == 11;
  invalid_leg = fault;
  drive::straight_config base;
  base.motion.wheel_diameter_mm = 69.85;
  base.motion.motor_revs_per_wheel_rev = 1.2;
  base.left_forward.kS = 400;
  base.left_forward.kV = 16;
  base.left_forward.calibrated = true;
  base.left_reverse = base.right_forward = base.right_reverse = base.left_forward;
  auto s = config::AutoStraightControl(base);
  auto t = config::AutoTurnControl(drive::turn_config());
  t.left_forward = t.left_reverse = t.right_forward = t.right_reverse = base.left_forward;
  t.pid.kP = t.pid.kI = 20;
  t.pid.max_correction_mV = 2000;
  t.pid.max_integral_mV = 1200;
  t.correction_fraction = 3;
  drive::corner_config c;
  c.wheel_diameter_mm = 69.85;
  c.motor_revs_per_wheel_rev = 1.2;
  c.track_width_mm = 325;
  c.left_forward = c.left_reverse = c.right_forward = c.right_reverse = base.left_forward;
  c.pid.kP = c.pid.kI = 20;
  c.pid.max_correction_mV = 2000;
  c.pid.max_integral_mV = 1200;
  c.angle_tolerance_deg = 1.5;
  c.rate_tolerance_deg_s = 4;
  c.settle_ms = route_mode == 14 ? 250 : 0;
  c.timeout_ms = 30000;
  autonomous_program p;
  p.Configure(s, t, config::RouteCornerControl(c));
  drive::straight_feedback f;
  f.position.valid = f.velocity.valid = f.motors_online = f.inertial_ready = f.stopped = true;
  double l = 0, r = 0, x = 0, y = 0, lo_x = 0, hi_x = 0, lo_y = 0, hi_y = 0;
  drive::pose pose;
  const bool anchored = route_mode == 15 || route_mode == 16;
  if (anchored) {
    x = pose.x_mm = start_x;
    y = pose.y_mm = start_y;
    pose.heading_deg = turn_deg;
    pose.valid = true;
    p.ObservePose(pose);
  }
  if (route_mode >= 17) f.heading_deg = turn_deg;
  bool crossed_while_turning = false;
  double previous_center = 0;
  p.Update(true, f, 0, route_mode == 14);
  int previous = 0, turns = 0, exits = 0, injected = 0;
  bool joined_distance_checked = false;
  for (int tick = 1; tick < 5000 && p.Info().active; ++tick) {
    const auto v = p.Info();
    const auto motor = [](int mv) { return std::copysign(std::max(0., std::abs(mv) - 400.) / 16, mv); };
    l += (motor(v.left_mV) - l) * response;
    r += (motor(v.right_mV) - r) * right_response;
    // 末段推到固定物体，普通路线即使同样受阻，也不允许按 Goal 接触结束。
    if (fault == 19 && v.rolling.phase == 3 && v.rolling.segment_remaining_mm < 200) {
      if (!injected) injected = tick;
      l = r = 0;
      if (route_mode == 19 && tick - injected == 15) {
        assert(v.active && !v.rolling.goal_contact);
        return;
      }
    }
    const double dh = (r - l) * 6 * 69.85 / 1.2 / 325 / 2 * .02;
    const double ds = (l + r) / 2 * 3.141592653589793 * 69.85 / (60 * 1.2) * .02;
    const double mid = (f.heading_deg + (anchored ? turn_deg : 0) + dh / 2) * 3.141592653589793 / 180;
    x += ds * std::cos(mid);
    y += ds * std::sin(mid);
    lo_x = std::min(lo_x, x);
    hi_x = std::max(hi_x, x);
    lo_y = std::min(lo_y, y);
    hi_y = std::max(hi_y, y);
    f.heading_deg += dh;
    f.position.left_deg += l * .12;
    f.position.right_deg += r * .12;
    f.velocity.left_rpm = l;
    f.velocity.right_rpm = r;
    f.velocity.time_ms = tick * 20;
    ++f.velocity.sequence;
    f.stopped = std::fabs(l) < 5 && std::fabs(r) < 5;
    if (fault == 20 || fault == 21) {
      if (!injected && l > 450 && r > 450) injected = tick;
      f.velocity.valid = !(injected && tick - injected <= fault - 20);
      if (!f.velocity.valid) {
        f.quality.dt_ms = 20;
        f.quality.left.position_pair_mask = f.quality.right.position_pair_mask = 15;
        f.quality.left.jump_mask = f.quality.right.jump_mask = 15;
        for (int i = 0; i < 4; ++i)
          f.quality.left.raw_rpm[i] = f.quality.right.raw_rpm[i] = 760;
      }
    }
    if (fault == 1 && tick == 70)
      f.inertial_ready = false;
    if (fault == 3 && tick == 70)
      f.motors_online = false;
    if (fault == 4 && tick == 70)
      f.position.valid = false;
    if (fault == 5 && tick == 70) {
      f.velocity.valid = false;
      f.quality.dt_ms = 20;
      f.quality.right.jump_mask = 4;
      f.quality.right.raw_rpm[2] = 758;
    }
    if (fault == 7 && tick >= 70)
      f.velocity.sequence = 69;  // 模拟一直读到同一份测速快照。
    if ((fault == 9 || fault == 10) && tick == 70) {
      assert(p.Info().motion == autonomous_motion::rolling);
      if (fault == 9) {
        p.CancelRolling();
        assert(p.Info().left_mV == 0 && p.Info().right_mV == 0);
      } else {
        // 忙时所有其他动作都不得抢占；取消旧圆角不应影响当前移动转向。
        assert(!p.StartDriveStraight(100, 100));
        assert(!p.StartTurnRelative(90, 100));
        assert(!p.StartDriveCorner(100, 90, 100, 100));
        assert(!p.StartRollingPath(nullptr, 0));
        assert(!p.StartRollingDriveTurnDrive(100, 90, 100, 100, 150, 1000));
        assert(!p.StartPushFor(100));
        p.CancelCorner();
        assert(p.Info().left_mV == v.left_mV && p.Info().right_mV == v.right_mV);
        assert(p.RollingState() == drive::rolling_state::running);
      }
    }
    if (fault == 6 && tick == 70) {
      p.CancelRoutine();
      break;
    }
    if (anchored) {
      pose.x_mm = x;
      pose.y_mm = y;
      pose.heading_deg = f.heading_deg + turn_deg;
      pose.time_ms = tick * 20;
      p.ObservePose(pose);
    }
    // 在冲刺中插入位置跳变、航向偏差或场控禁用，实际轮位不跟着假读数变化。
    auto input = f;
    if (fault >= 22 && !injected && v.rolling.phase == 3 && l > 400 && r > 400)
      injected = tick;
    if (injected && ((fault == 22 && tick == injected) || fault == 23)) {
      input.position.left_deg += 350;
      input.position.right_deg += 350;
    }
    if (fault == 24 && tick == injected)
      input.heading_deg += 18;
    // 模拟挂住后持续偏航，或同样幅度的单帧跳变。
    if (injected && (fault == 26 || (fault == 27 && tick == injected)))
      input.heading_deg = -103;
    p.Update(!(fault == 2 && tick >= 70) && !(fault == 25 && injected), input, tick * 20, route_mode == 14);
    const auto& info = p.Info().rolling;
    assert(p.Info().corner.state != drive::corner_state::running ||
           p.Info().motion == autonomous_motion::corner);
    assert(info.state != drive::rolling_state::running || p.Info().motion == autonomous_motion::rolling);
    if (p.Info().motion != autonomous_motion::rolling) {
      previous = 0;
      continue;
    }
    if (route_mode == 10 && !joined_distance_checked && info.completed_turns == 1 && info.phase == 3) {
      assert(info.segment_remaining_mm > 285 && info.segment_remaining_mm <= 300);
      joined_distance_checked = true;
    }
    assert(std::abs(p.Info().left_mV) <= 12000 && std::abs(p.Info().right_mV) <= 12000);
    const double speed_limit = route_mode >= 18 ? 600 : 540;
    assert(std::fabs(info.left_target_rpm) <= speed_limit + 1e-6 && std::fabs(info.right_target_rpm) <= speed_limit + 1e-6);
    assert(info.completed_turns <= info.total_turns);
    if ((route_mode == 0 || route_mode == 4 || route_mode == 5 || route_mode >= 7) && p.Info().active)
      assert(p.Info().step == 0);  // 整批完成才推进命令表，中间不另启控制器。
    if (info.completed_turns < info.total_turns && info.distance_mm > 50 &&
        info.state == drive::rolling_state::running)
      assert((f.velocity.left_rpm + f.velocity.right_rpm) / 2 > 1);
    if (previous != 2 && info.phase == 2) {
      if (route_mode == 15 && turns == 0) assert(info.distance_mm >= 120);
      ++turns;
      if (route_mode >= 17) {
        assert(info.distance_mm <= (route_mode >= 18 ? -230 : -300) && info.measured_entry_mm_s < 0);
        assert(std::fabs(info.measured_entry_mm_s) <= 150 * 1.15);
      } else
        assert(info.center_rpm > 0);
    }
    if (previous == 2 && info.phase == 3) {
      ++exits;
      assert(info.center_rpm > 0);
    }
    if (info.phase == 2 && info.state == drive::rolling_state::running) {
      if (route_mode >= 17) {
        const double actual_center = (l + r) / 2;
        const bool correct_turn = route_mode >= 18 ? r > l : r < l;
        if (previous_center <= 0 && actual_center > 0 && correct_turn && !f.stopped)
          crossed_while_turning = true;
      } else
        assert(info.center_rpm > 0 && (info.distance_mm <= 5 || !f.stopped));
    }
    previous_center = (l + r) / 2;
    previous = info.phase;
  }
  std::printf(
      "Rolling route%d lag%.2f/%.2f fault%d: %s turns%d exits%d t%.0f pose(%.1f,%.1f,%.2f) size%.1f/%.1f\n",
      route_mode, response, right_response, fault, p.Info().status, turns, exits, p.Info().time_ms, x, y,
      anchored ? pose.heading_deg : f.heading_deg, hi_x - lo_x, hi_y - lo_y);
  if (fault == 19) {
    assert(injected && route_mode == 18 && p.Info().rolling.goal_contact);
    assert(p.Info().finished && p.Info().result == route_result::done && !std::strcmp(p.Info().status, "GOAL STOP"));
    assert(p.Info().time_ms - injected * 20 >= 100 && p.Info().time_ms - injected * 20 <= 140);
    assert(!p.Info().left_mV && !p.Info().right_mV);
    return;
  }
  if (goal_sprint_ms > 0) {
    const auto& end = p.Info();
    assert(end.finished && !end.left_mV && !end.right_mV);
    if (fault == 23) {
      assert(injected && !std::strcmp(end.status, "POSITION JUMP"));
    } else if (fault == 25) {
      assert(injected && end.result == route_result::cancelled);
    } else if (fault == 26) {
      assert(injected && end.result == route_result::error && !std::strcmp(end.status, "GOAL YAW"));
      assert(end.time_ms == injected * 20 + 100);
    } else if (goal_sprint_ms == 200) {
      assert(!std::strcmp(end.status, "GOAL TIME"));
    } else {
      assert(end.result == route_result::done && !end.rolling.goal_contact);
      assert(end.rolling.segment_remaining_mm <= 0 && end.rolling.segment_remaining_mm > -25);
      if (fault == 21) assert(end.rolling.feedforward_only_ms == 40);
      if (fault == 22) assert(end.rolling.deferred_positions == 1);
      if (fault == 24) assert(end.rolling.peak_exit_error_deg > 15);
    }
    return;
  }
  if (fault == 20 || fault == 21) {
    assert(injected && p.Info().rolling.bridged_samples == 1);
    if (fault == 21) {
      assert(p.Info().result == route_result::error && !std::strcmp(p.Info().status, "SPEED ERR"));
      assert(p.Info().time_ms == (injected + 1) * 20 && !p.Info().left_mV && !p.Info().right_mV);
      return;
    }
  }
  if (route_mode == 17 || route_mode == 18) {
    assert(!p.Info().rolling.goal_contact);
    const double rad = 3.141592653589793 / 180;
    const double before = route_mode == 18 ? -230 : -300, after = route_mode == 18 ? 1400 : 600;
    const double heading = route_mode == 18 ? -78 : 77;
    const double target_x = before * std::cos(turn_deg * rad) + after * std::cos(heading * rad);
    const double target_y = before * std::sin(turn_deg * rad) + after * std::sin(heading * rad);
    assert(p.Info().result == route_result::done && turns == 1 && exits == 1 && crossed_while_turning);
    assert(std::hypot(x - target_x, y - target_y) <= 5 && std::fabs(f.heading_deg - heading) <= 1.5);
    assert(std::fabs(p.Info().rolling.exit_rate_deg_s) <= t.minimum_rate_deg_s);
    assert(p.Info().rolling.peak_exit_error_deg <= c.max_heading_error_deg);
    return;
  }
  if (route_mode == 16) {
    assert(p.Info().result == route_result::done && turns == 1 && exits == 1);
    assert(std::hypot(x - 893, y - 265) <= 5 && std::fabs(pose.heading_deg - 77) <= 1.5);
    return;
  }
  if (route_mode == 15) {
    assert(p.Info().result == route_result::done && turns == 2 && exits == 2);
    assert(std::hypot(x - 736, y + 350) <= 5 && std::fabs(pose.heading_deg + 5) <= 1.5);
    return;
  }
  if (route_mode == 14) {
    assert(p.Info().result == route_result::done && turns == 1 && exits == 1);
    assert(p.Info().time_ms < 2580);
    assert(p.Info().rolling.measured_entry_mm_s > 0 && p.Info().rolling.measured_entry_mm_s <= 345.001);
    assert(std::hypot(x - 799.13, y - 135.) <= 5.);
    assert(std::fabs(f.heading_deg - 30.) <= 1.5 && f.stopped);
    return;
  }
  if ((!fault || fault == 8 || fault == 10) && route_mode != 8 && route_mode < 11) {
    assert(p.Info().result == route_result::done);
    const unsigned expected = route_mode == 9                      ? 16
                              : route_mode == 10                   ? 2
                              : route_mode == 0                    ? 4
                              : route_mode == 1                    ? 0
                              : route_mode == 2                    ? 1
                              : route_mode == 3 || route_mode == 7 ? 2
                                                                   : 3;
    if (route_mode != 1 && route_mode != 3 && route_mode != 6)
      assert(p.Info().rolling.completed_turns == expected && p.Info().rolling.total_turns == expected);
    if (route_mode != 7)
      assert(turns == static_cast<int>(expected) && exits == turns);
    const double heading = route_mode == 9                      ? 480
                           : route_mode == 10                   ? 0
                           : route_mode == 0                    ? 360
                           : route_mode == 4                    ? 60
                           : route_mode == 6                    ? 30
                           : route_mode == 1 || route_mode == 2 ? turn_deg
                                                                : 0;
    // 独立动作按起步实际朝向取相对角；只有同一连续块共享累加目标。
    const double final_reference = route_mode == 3   ? p.Info().drive.heading.target_deg
                                   : route_mode == 6 ? p.Info().rolling.reference_deg
                                                     : heading;
    assert(std::fabs(f.heading_deg - final_reference) <= 1.5);
    assert(f.stopped);
    if (route_mode == 0 || route_mode == 4 || route_mode == 5 || route_mode >= 7)
      assert(p.Info().step == expected + (followup ? 1 : 0));
    if (route_mode == 10)
      assert(joined_distance_checked);
  } else {
    assert(p.Info().finished && p.Info().result != route_result::done);
  }
  assert(p.Info().left_mV == 0 && p.Info().right_mV == 0);
  if (fault == 5 || fault == 7) {
    const auto& fault_info = p.Info().rolling.speed_fault;
    assert(p.Info().motion == autonomous_motion::rolling && std::strcmp(p.Info().status, "SPEED ERR") == 0);
    assert(fault_info.reason && std::strcmp(fault_info.reason, fault == 5 ? "INVALID" : "STALE") == 0);
    assert(fault_info.sequence == f.velocity.sequence);
    if (fault == 5)
      assert(fault_info.quality.dt_ms == 20 && fault_info.quality.right.jump_mask == 4 &&
             fault_info.quality.right.raw_rpm[2] == 758);
  }
  if (route_mode >= 11) {
    assert(std::strcmp(p.Info().status, "TIMEOUT") == 0);
    if (route_mode == 12)
      assert(p.Info().rolling.elapsed_ms == 100 && p.Info().rolling.completed_turns == 0);
    else
      assert(p.Info().rolling.elapsed_ms > 100 && p.Info().rolling.completed_turns == 1);
    if (route_mode == 13)
      assert(p.Info().rolling.elapsed_ms == 2500);
  }
  if (route_mode == 8) {
    assert(p.Info().time_ms == 0 && std::strcmp(p.Info().status, "ROLL TOO LONG") == 0);
  }
  if (fault >= 12) {
    assert(p.Info().time_ms == 0 && p.Info().rolling.distance_mm == 0);
    assert(std::strcmp(p.Info().status, (fault == 15 || fault == 16) ? "ROLL END DIST" : "ROLL CONFIG") == 0);
  }
  if (fault == 11)
    assert(std::strcmp(p.Info().status, "CONTROL OWNER") == 0);
}
int main() {
  turn_deg = -120;
  route_mode = 19;
  Run(.25, .25, 19);
  route_mode = 18;
  goal_sprint_ms = 1800;
  for (int fault : {0, 19, 21, 22, 23, 24, 25, 26, 27})
    Run(.25, .25, fault);
  goal_sprint_ms = 200;
  Run(.25, .25);
  goal_sprint_ms = 0;
  for (int fault : {19, 20, 21})
    Run(.25, .25, fault);
  for (double h : {-107.71, -120.30}) {
    turn_deg = h;
    for (double left : {.12, .25})
      for (double right : {.12, .25})
        Run(left, right);
  }
  route_mode = 17;
  for (double h : {114., 115., 116.}) {
    turn_deg = h;
    for (double left : {.12, .25})
      for (double right : {.12, .25})
        Run(left, right);
  }
  route_mode = 15;
  for (double h : {-44.6, -43.5, -42.9}) {
    turn_deg = h;
    for (double left : {.12, .25})
      for (double right : {.12, .25})
        Run(left, right);
  }
  route_mode = 16;
  const double pickup_starts[][3] = {{759, -312, 115}, {758, -322, 114.8}, {757, -307, 115.6}};
  for (const auto& start : pickup_starts) {
    start_x = start[0];
    start_y = start[1];
    turn_deg = start[2];
    for (double left : {.12, .25})
      for (double right : {.12, .25})
        Run(left, right);
  }
  turn_deg = 90;
  route_mode = 14;
  for (double left : {.12, .18, .25, .35})
    for (double right : {.12, .18, .25, .35})
      Run(left, right);
  route_mode = 0;
  for (double speed : {150., 200.}) {
    entry_mm_s = speed;
    for (double a : {.12, .25})
      for (double b : {.12, .25})
        Run(a, b);
  }
  Run(.25, .25, 1);
  Run(.25, .25, 2);
  for (int fault : {3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18})
    Run(.25, .25, fault);
  for (int mode : {1, 2}) {
    route_mode = mode;
    for (double angle : {-150., -120., -90., -30., 30., 90., 120., 150.}) {
      turn_deg = angle;
      Run(.25, .25);
    }
  }
  for (int mode : {3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13}) {
    route_mode = mode;
    for (double a : {.12, .25})
      for (double b : {.12, .25})
        Run(a, b);
  }
}
