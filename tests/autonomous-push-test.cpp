#include "autonomous.h"
#include <cassert>
#include <cstdio>
#include <limits>
int scenario = 0;
double handoff_mm = 0;
void autonomous_program::RunRoutine() {
  using namespace route;
  if (scenario == 6 || scenario == 7) {
    auto approach = DriveStraight(250, 350, 4000);
    approach.push_handoff_mm = 20;
    approach.push_entry_limit_rpm = 100;
    RunRoute({approach, PushFor(380, scenario == 7 ? -4 : 4, 2500)}, pace::sprint);
  } else if (scenario == 5) {
    auto approach = DriveStraight(405, 300, 4000);
    approach.push_handoff_mm = handoff_mm;
    RunRoute({approach, PushFor(300, 4, 3000)}, pace::sprint);
  } else if (scenario == 2)
    RunRoute({PushFor(std::numeric_limits<double>::quiet_NaN(), route::DEFAULT_PUSH_VOLTS, 100000),
              DriveStraight(0, route::DEFAULT_DRIVE_RPM, 100000)});
  else if (scenario == 3)
    RunRoute({PushFor(0, route::DEFAULT_PUSH_VOLTS, 100000), Wait(0, 100000),
              DriveStraight(0, route::DEFAULT_DRIVE_RPM, 100000)});
  else
    RunRoute({PushFor(1000, scenario == 4 ? -4.0 : route::DEFAULT_PUSH_VOLTS, 100000), Wait(100, 100000),
              DriveStraight(0, route::DEFAULT_DRIVE_RPM, 100000)});
  if (info.active && info.motion == autonomous_motion::push && PushState() == drive::push_state::running) {
    assert(!StartDriveStraight(50, 100) && !StartTurnRelative(90, 100));
    assert(!StartPushFor(500));
  }
}
// 重放蓝座前停住时的编码器距离，区分提前交接、普通直行及窗口外的超时。
void CheckGoalApproach(double distance_mm, double window_mm, bool expect_push) {
  scenario = 5;
  handoff_mm = window_mm;
  autonomous_program p;
  drive::straight_config s;
  s.motion.wheel_diameter_mm = 69.85;
  s.motion.motor_revs_per_wheel_rev = 1.2;
  s.left_forward.calibrated = true;
  s.left_forward.kV = 16;
  s.left_reverse = s.right_forward = s.right_reverse = s.left_forward;
  p.Configure(s);
  drive::straight_feedback f;
  f.position.valid = f.velocity.valid = f.inertial_ready = f.motors_online = true;
  int push_ticks = 0;
  for (int time = 0; time <= 5000 && !p.Info().finished; time += 20) {
    f.position.left_deg = f.position.right_deg =
        (time ? distance_mm : 0) * 360 * 1.2 / (69.85 * 3.141592653589793);
    f.velocity.sequence++;
    f.velocity.time_ms = time;
    f.stopped = time == 0 || time >= 1200;
    p.Update(true, f, time);
    if (p.Info().motion == autonomous_motion::push && p.Info().left_mV != 0) {
      assert(time >= 1200 && p.Info().left_mV == 4000 && p.Info().right_mV == 4000);
      ++push_ticks;
    }
  }
  assert(p.Info().finished && push_ticks == (expect_push ? 15 : 0));
  const auto& h = p.Info().handoff;
  assert(h.push_step == (expect_push ? 1u : 0u));
  if (expect_push) assert(h.stopped && std::fabs(h.remaining_mm - (405 - distance_mm)) < .01);
  assert(std::strcmp(p.Info().status, expect_push ? "DONE" : "TIMEOUT") == 0);
}
void CheckMovingPush(bool disable, bool opposite_push) {
  scenario = opposite_push ? 7 : 6;
  autonomous_program p;
  drive::straight_config s;
  s.motion.wheel_diameter_mm = 69.85;
  s.motion.motor_revs_per_wheel_rev = 1.2;
  s.left_forward.calibrated = true;
  s.left_forward.kV = 16;
  s.left_reverse = s.right_forward = s.right_reverse = s.left_forward;
  p.Configure(s);
  drive::straight_feedback f;
  f.position.valid = f.velocity.valid = f.inertial_ready = f.motors_online = true;
  int powered_ticks = 0;
  for (int time = 0; time < 2000 && !p.Info().finished; time += 20) {
    // 先在窗口外，再依次给超速、单侧反转和允许的同向轮速。
    const double distance = time < 420 ? time * .5 : time == 420 ? 229 : 232;
    f.position.left_deg = f.position.right_deg = distance * 360 * 1.2 / (69.85 * 3.141592653589793);
    f.stopped = time == 0 || time >= 860;
    f.velocity.left_rpm = f.stopped ? 0 : time == 460 ? -4 : 80;
    f.velocity.right_rpm = time == 440 ? 101 : f.stopped ? 0 : 85;
    f.velocity.sequence++;
    f.velocity.time_ms = time;
    if (time >= 500) f.heading_deg = -6;
    p.Update(!disable || time < 500, f, time);
    if (!opposite_push && time < 480) assert(p.Info().step == 0);
    if (time == 460) assert(p.Info().left_mV != 0 || p.Info().right_mV != 0);
    if (p.Info().step == 1 && p.Info().left_mV != 0) {
      assert(time == 480 + powered_ticks * 20 && p.Info().left_mV == 4000 && p.Info().right_mV == 4000);
      ++powered_ticks;
    }
  }
  assert(p.Info().finished && p.Info().left_mV == 0 && p.Info().right_mV == 0);
  assert(powered_ticks == (opposite_push ? 0 : disable ? 1 : 19));
  const auto& heading = p.Info().push_heading;
  assert(heading.finished == (!opposite_push && !disable));
  if (heading.finished)
    assert(heading.step == 1 && heading.before_deg == 0 && heading.after_deg == -6);
  const auto& h = p.Info().handoff;
  if (!opposite_push) {
    assert(h.push_step == 1 && h.time_ms == 480 && !h.stopped && h.left_rpm == 80 && h.right_rpm == 85);
    assert(std::fabs(h.remaining_mm - 18) < .01);
  }
  assert(std::strcmp(p.Info().status, opposite_push ? "ROUTE CONFIG" : disable ? "DISABLED" : "DONE") == 0);
}
int main() {
  CheckMovingPush(false, false);
  CheckMovingPush(true, false);
  CheckMovingPush(false, true);
  CheckGoalApproach(399.56, 12, true);
  CheckGoalApproach(396.52, 12, true);
  CheckGoalApproach(396.52, 0, false);
  CheckGoalApproach(392, 12, false);
  CheckGoalApproach(413, 12, false);
  // 最近四次超时所停的位置；只放行最后一段规定范围内的交接。
  for (double distance : {392.63, 392.55, 389.58, 382.42}) {
    CheckGoalApproach(distance, 12, false);
    CheckGoalApproach(distance, 25, true);
  }
  CheckGoalApproach(379, 25, false);
  for (int which = 0; which < 5; ++which) {
    scenario = which;
    autonomous_program p;
    drive::straight_config s;
    s.motion.wheel_diameter_mm = 69.85;
    p.Configure(s);
    drive::straight_feedback f;
    f.motors_online = f.inertial_ready = f.position.valid = f.velocity.valid = f.stopped = true;
    int powered = 0;
    for (int time = 0; time < 2000 && !p.Info().finished; time += 20) {
      f.velocity.sequence++;
      f.velocity.time_ms = time;
      p.Update(!(which == 1 && time >= 400), f, time);
      if (p.Info().left_mV) {
        const int expected_mV = which == 4 ? -4000 : 4000;
        assert(p.Info().left_mV == expected_mV && p.Info().right_mV == expected_mV);
        ++powered;
      }
      if (time >= 1000)
        assert(p.Info().left_mV == 0 && p.Info().right_mV == 0);
    }
    assert(p.Info().finished);
    if (which == 0 || which == 4)
      assert(p.Info().result == route_result::done && p.Info().step == 3 && powered == 50);
    if (which == 1)
      assert(p.Info().result == route_result::cancelled && p.Info().step == 0 && powered == 20);
    if (which == 2)
      assert(p.Info().result == route_result::error && p.Info().step == 0 && powered == 0);
    if (which == 3)
      assert(p.Info().result == route_result::done && p.Info().step == 3 && powered == 0);
    assert(p.Info().left_mV == 0 && p.Info().right_mV == 0);
  }
  std::puts(
      "Autonomous PushFor checks passed: cold-start observe/reset, one-second stalled push, follow-on "
      "Wait/drive, exclusive ownership, disable and invalid/zero duration.");
}
