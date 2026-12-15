#include "autonomous.h"
#include "mechanisms.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <limits>

// 默认测试固定的机构组合；BARTMOSS_IMPORTED_ROUTE仅在核验导入的10号路线时按需启用，
// 避免后续用户改路线参数，就把合法的新路线误判成旧路线回归失败。
#ifndef BARTMOSS_IMPORTED_ROUTE
static int scenario = 0;
static route::command requested = route::ClawClose(500, 12, 1000);
void autonomous_program::RunRoutine() {
  using namespace route;
  using mechanism::channel;
  if (scenario == 0)
    RunRoute({ClawClose(500, 12, 1000), WaitMechanism(channel::claw, 1000), Wait(500, 1000),
              LiftTo(100, 6000), DriveStraight(300, 540, 5000), ClawOpen(300, 12, 1000)});
  else if (scenario == 1)
    RunRoute({requested, DriveStraight(300, 540, 5000)});
  else if (scenario == 2)
    RunRoute({ClawClose(30, 12, 100), WaitMechanism(channel::claw, 100),
              StartMechanism(channel::claw, mechanisms::preset::claw_close, 1000)});
  else if (scenario == 3)
    RunRoute({LiftTo(100, 100)});
  else if (scenario == 4)
    RunRoute({ClawOpen(0, 4.5, 100)});
  else if (scenario == 6)
    RunRoute({ClawClose(30, 12, 2, 50), WaitMechanism(channel::claw, 100),
              Wait(200, 300), ClawOpen(30, 12, 100), WaitMechanism(channel::claw, 100)});
  else if (scenario == 10 || scenario == 11)
    RunRoute({HoldArmDown(scenario == 10 ? 2000 : 300), Wait(0, 1000), PushFor(600, -3.5, 3000),
              LiftTo(50, 3000), WaitMechanism(channel::arm, 3000)});
  else if (scenario == 12 || scenario == 13)
    RunRoute({HoldArmDown(4000), Wait(0, 1000), PushForToggle(600, -3.5, 1.5, 200, 2300, 3000),
              Wait(scenario == 12 ? 1800 : 0, 2500), LiftTo(50, 3000), WaitMechanism(channel::arm, 3000)});
  else if (scenario == 8 || scenario == 9)
    RunRoute({ClawClose(30, 12, 4, 300), LiftTo(65, 3000), WaitMechanism(channel::arm, 3000),
              LiftTo(25, 3000), WaitMechanism(channel::arm, 3000),
              scenario == 8 ? WaitMechanism(channel::claw, 500) : Wait(10, 500), ClawOpen(30, 12, 300)});
  else if (scenario == 7)
    RunRoute({ClawClose(30, 12, 4, 100), WaitMechanism(channel::claw, 100),
              LiftTo(100, 100), WaitMechanism(channel::arm, 100), Wait(200, 300),
              LiftTo(30, 4000), WaitMechanism(channel::arm, 4000), ClawOpen(30, 12, 100)});
  else
    RunRoute({ClawClose(500, 12, 50), DriveStraight(300, 540, 5000)});
}
#endif

struct robot {
  autonomous_program program;
  mechanisms::lift_adapter arm;
  mechanisms::claw_adapter claw{1};
  drive::straight_feedback frame;
  mechanisms::feedback arm_frame;
  manual::output applied;
  double left_rpm = 0, right_rpm = 0, arm_deg = 0, arm_rate = 0;
  int now = 0;
  bool claw_online = true, arm_online = true, overlap = false, drive_before_close = false;
  bool block_descent = false;
  bool saw_12 = false, saw_6 = false, saw_open = false;
  robot() {
    drive::straight_config straight;
    straight.motion.wheel_diameter_mm = 69.85;
    straight.motion.motor_revs_per_wheel_rev = 1.2;
    straight.left_forward.kS = 400;
    straight.left_forward.kV = 16;
    straight.left_forward.calibrated = true;
    straight.right_forward = straight.left_reverse = straight.right_reverse = straight.left_forward;
    drive::turn_config turn;
    turn.left_forward = turn.right_forward = turn.left_reverse = turn.right_reverse = straight.left_forward;
    program.Configure(straight, turn);
    assert(program.BindMechanism(mechanism::channel::arm, arm));
    assert(program.BindMechanism(mechanism::channel::claw, claw));
    frame.motors_online = frame.inertial_ready = frame.position.valid = frame.velocity.valid = frame.stopped =
        true;
    arm_frame.arm_online = arm_frame.arm_valid = true;
    arm.Observe(arm_frame, false, 0);
    claw.Observe(true, false, 0);
    program.Update(false, frame, 0);
  }
  void Tick(bool allowed = true, bool fresh_arm = true, bool fresh_claw = true) {
    now += 10;
    const auto old = program.Info();
    const auto motor = [](int mv) {
      return std::copysign(std::max(0., std::fabs(static_cast<double>(mv)) - 400) / 16, mv);
    };
    left_rpm += (motor(old.left_mV) - left_rpm) * .2;
    right_rpm += (motor(old.right_mV) - right_rpm) * .2;
    frame.position.left_deg += left_rpm * .06;
    frame.position.right_deg += right_rpm * .06;
    frame.velocity.left_rpm = left_rpm;
    frame.velocity.right_rpm = right_rpm;
    frame.velocity.time_ms = now;
    ++frame.velocity.sequence;
    frame.stopped = std::fabs(left_rpm) < 5 && std::fabs(right_rpm) < 5;
    arm_rate += (applied.arm_mV / 120.0 - arm_rate) * .2;
    arm_deg += arm_rate * .01;
    if (block_descent && applied.arm_mV < 0 && arm_deg <= 45) {
      arm_deg = 45;
      arm_rate = 0;
    }
    arm_frame.left_deg = arm_frame.right_deg = arm_deg;
    arm_frame.left_deg_s = arm_frame.right_deg_s = arm_rate;
    arm_frame.arm_online = arm_online;
    if (fresh_arm)
      arm.Observe(arm_frame, allowed, now);
    if (fresh_claw)
      claw.Observe(claw_online, allowed, now);
    program.Update(allowed, frame, now);
    applied = manual::output();
    program.ApplyMechanisms(applied);
    saw_12 |= applied.claw_mV == 12000;
    saw_6 |= applied.claw_mV == 6000;
    saw_open |= applied.claw_mV == -12000;
    const bool driving = program.Info().left_mV != 0 || program.Info().right_mV != 0;
    overlap |= driving && applied.arm_mV != 0;
    drive_before_close |= driving && now < 1010;
  }
  void Run() {
    for (int tick = 0; tick < 1500 && !program.Info().finished; ++tick)
      Tick();
  }
};

int main() {
  robot normal;
  normal.Tick();
  assert(normal.applied.claw_mV == 12000);  // 首个自动周期已经闭爪，不沿用菜单禁用状态。
  normal.Run();
  if (normal.program.Info().result != route_result::done) {
    std::printf("Imported route got %s at step %u, arm %.2f target %.2f t=%d\n", normal.program.Info().status,
                normal.program.Info().step, normal.arm.LiftInfo().position_deg(),
                normal.arm.LiftInfo().target_deg, normal.now);
    std::fflush(stdout);
  }
  assert(normal.program.Info().result == route_result::done);
  assert(normal.overlap && !normal.drive_before_close && normal.saw_12 && normal.saw_open);
  assert(normal.arm.LiftInfo().target_deg == 100);
  assert(normal.arm.LiftInfo().left_deg >= 100 && normal.arm.LiftInfo().right_deg >= 100);
  assert(normal.arm.LiftInfo().position_deg() <= 105);
  assert(normal.applied.arm_mV == 0 && normal.applied.claw_mV == 0);
  assert(normal.program.Info().left_mV == 0 && normal.program.Info().right_mV == 0);

  robot cancel;
  while (!cancel.overlap && cancel.now < 2000)
    cancel.Tick();
  assert(cancel.overlap);
  cancel.Tick(false);
  assert(cancel.program.Info().result == route_result::cancelled);
  assert(cancel.applied.arm_mV == 0 && cancel.applied.claw_mV == 0);
  assert(cancel.program.Info().left_mV == 0 && cancel.program.Info().right_mV == 0);

  robot offline;
  offline.claw_online = false;
  offline.Tick();
  assert(offline.program.Info().result == route_result::error && offline.program.Info().step == 0);
  assert(offline.program.Info().left_mV == 0 && offline.applied.claw_mV == 0);

  robot lost;
  lost.Tick();
  lost.claw_online = false;
  lost.Tick();
  assert(lost.program.Info().result == route_result::error && lost.applied.claw_mV == 0);

  robot arm_lost;
  while (!arm_lost.overlap && arm_lost.now < 2000)
    arm_lost.Tick();
  arm_lost.arm_online = false;
  arm_lost.Tick();
  assert(arm_lost.program.Info().result == route_result::error);
  assert(arm_lost.program.Info().left_mV == 0 && arm_lost.applied.arm_mV == 0);
  // 机构故障撤掉正在直行的底盘；本地自动回手动前仍有多个使能周期。
  const char* first_fault = arm_lost.program.Info().status;
  const auto fault_step = arm_lost.program.Info().step;
  for (int tick = 0; tick < 300; ++tick) {
    arm_lost.Tick();
    const auto& end = arm_lost.program.Info();
    assert(end.finished && !end.active && end.result == route_result::error);
    assert(end.step == fault_step && std::strcmp(end.status, first_fault) == 0);
    assert(end.left_mV == 0 && end.right_mV == 0 && arm_lost.applied.arm_mV == 0);
  }

  robot stale;
  while (!stale.overlap && stale.now < 2000)
    stale.Tick();
  stale.Tick(true, false);
  assert(stale.program.Info().result == route_result::error);
  assert(stale.program.Info().left_mV == 0 && stale.applied.arm_mV == 0);

#ifndef BARTMOSS_IMPORTED_ROUTE
  scenario = 1;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const route::command invalid[] = {route::LiftTo(601, 1000),       route::LiftTo(-1, 1000),
                                    route::LiftTo(nan, 1000),       route::ClawClose(500, 13, 1000),
                                    route::ClawClose(500, 0, 1000), route::ClawClose(500, nan, 1000),
                                    route::ClawOpen(-1, 12, 1000),  route::ClawOpen(5001, 12, 1000)};
  for (const auto& command : invalid) {
    requested = command;
    robot rejected;
    rejected.Tick();
    assert(rejected.program.Info().result == route_result::error);
    assert(rejected.program.Info().step == 0 && rejected.program.Info().left_mV == 0);
    assert(rejected.applied.arm_mV == 0 && rejected.applied.claw_mV == 0);
  }
  scenario = 2;
  robot preset;
  preset.Run();
  assert(preset.program.Info().result == route_result::done && preset.saw_12 && preset.saw_6);
  scenario = 3;
  robot arm_timeout;
  arm_timeout.Run();
  assert(arm_timeout.program.Info().result == route_result::done);
  assert(!std::strcmp(arm_timeout.program.Info().status, "DONE ARM TO"));
  assert(arm_timeout.program.Info().mechanisms.arm_timeouts == 1);
  assert(arm_timeout.now == 110 && arm_timeout.applied.arm_mV == 0);
  scenario = 4;
  robot zero;
  zero.Run();
  assert(zero.program.Info().result == route_result::done && zero.now == 10);
  scenario = 5;
  robot claw_timeout;
  claw_timeout.Run();
  assert(claw_timeout.program.Info().result == route_result::error && claw_timeout.now == 60);
  assert(claw_timeout.applied.claw_mV == 0 && claw_timeout.program.Info().left_mV == 0);
  scenario = 6;
  robot grip;
  for (int i = 0; i < 24; ++i) {
    grip.Tick();
    const int expected = grip.now < 40 ? 12000 : grip.now < 240 ? 2000 : -12000;
    assert(grip.applied.claw_mV == expected);
  }
  grip.Run();
  assert(grip.program.Info().result == route_result::done && grip.applied.claw_mV == 0);
  robot grip_offline;
  for (int i = 0; i < 5; ++i)
    grip_offline.Tick();
  assert(grip_offline.applied.claw_mV == 2000);
  grip_offline.claw_online = false;
  grip_offline.Tick();
  assert(grip_offline.program.Info().result == route_result::error && grip_offline.applied.claw_mV == 0);
  robot grip_cancel;
  for (int i = 0; i < 5; ++i)
    grip_cancel.Tick();
  grip_cancel.Tick(false);
  assert(grip_cancel.program.Info().result == route_result::cancelled && grip_cancel.applied.claw_mV == 0);

  scenario = 8;
  robot blocked;
  blocked.block_descent = true;
  while (blocked.arm_deg != 45 && blocked.now < 5000)
    blocked.Tick();
  assert(blocked.arm_deg == 45 && blocked.applied.arm_mV < 0);
  const int touch_ms = blocked.now;
  while (!blocked.saw_open && blocked.now < touch_ms + 300)
    blocked.Tick();
  assert(blocked.saw_open && blocked.applied.arm_mV == 0);
  assert(blocked.now - touch_ms >= 100 && blocked.now - touch_ms <= 130);
  assert(!std::strcmp(blocked.arm.LiftInfo().status, "CONTACT"));
  blocked.Run();
  const auto& placement = blocked.program.Info().placement;
  assert(placement.wait_step == 4 && placement.target_deg == 25 && placement.elapsed_ms >= 180);
  assert(placement.result && !std::strcmp(placement.result, "CONTACT"));
  assert(placement.actual_deg == 45 && placement.open_delay_ms == 0);
  assert(blocked.program.Info().mechanisms.arm_timeouts == 0 && blocked.program.Info().result == route_result::done);
  robot clear;
  clear.Run();
  assert(clear.saw_open && !std::strcmp(clear.arm.LiftInfo().status, "DONE"));
  assert(clear.program.Info().placement.result && !std::strcmp(clear.program.Info().placement.result, "DONE"));
  scenario = 9;
  robot ordinary;
  ordinary.block_descent = true;
  ordinary.Run();
  assert(ordinary.program.Info().mechanisms.arm_timeouts == 1);
  assert(!ordinary.program.Info().placement.result);
  scenario = 7;
  robot recovered;
  while (recovered.program.Info().mechanisms.arm_timeouts == 0 && recovered.now < 300)
    recovered.Tick();
  assert(recovered.program.Info().active && recovered.program.Info().step == 4);
  assert(recovered.applied.arm_mV == 0 && recovered.applied.claw_mV == 4000);
  recovered.Run();
  const auto& end = recovered.program.Info();
  assert(end.result == route_result::done && end.mechanisms.arm_timeouts == 1 && recovered.saw_open);
  assert(recovered.arm.LiftInfo().left_deg >= 30 && recovered.arm.LiftInfo().right_deg >= 30);
  scenario = 10;
  robot toggle;
  toggle.arm_deg = 1.8;
  toggle.Tick();
  assert(toggle.applied.arm_mV < 0 && toggle.program.Info().step == 2);
  while (toggle.now < 600 && toggle.arm.LiftInfo().result == mechanisms::state::running)
    toggle.Tick();
  assert(toggle.arm.LiftInfo().result == mechanisms::state::done && toggle.arm_deg <= 1 && toggle.applied.arm_mV == 0);
  assert(toggle.applied.arm_stop == manual::stopping::hold);
  toggle.arm_deg = 2.5;
  toggle.Tick();
  assert(toggle.applied.arm_mV == -650);
  toggle.arm_deg = .8;
  toggle.Tick();
  assert(toggle.applied.arm_mV == 0);
  toggle.Run();
  assert(toggle.program.Info().result == route_result::done && toggle.arm_deg >= 50);
  // 回零受阻时照常贴墙。下一次抬臂可以提前接管，也可以在回零超时后启动。
  for (int mode : {10, 11}) {
    scenario = mode;
    robot stuck;
    stuck.arm_deg = 10;
    stuck.block_descent = true;
    for (int i = 0; i < 40; ++i)
      stuck.Tick();
    assert(stuck.program.Info().step == 2 && stuck.program.Info().left_mV == -3500);
    if (mode == 11) assert(stuck.applied.arm_mV == 0);
    stuck.Run();
    assert(stuck.program.Info().result == route_result::done && stuck.arm_deg >= 50);
    assert(stuck.program.Info().mechanisms.arm_timeouts == (mode == 11 ? 1u : 0u));
  }
  scenario = 10;
  robot rebound;
  for (int i = 0; i < 60; ++i) {
    if (i >= 25)
      rebound.arm_deg = 3;
    rebound.Tick();
    if (i == 26) assert(rebound.applied.arm_mV == -650);
    if (i >= 50) assert(rebound.applied.arm_mV == 0 && rebound.program.Info().active);
  }
  rebound.Run();
  assert(rebound.program.Info().result == route_result::done && rebound.arm_deg >= 50);
  // 贴墙前的倒车不计入离墙行程，手臂在零位仍施加预紧，两轮差速只计平均前进量。
  scenario = 12;
  robot preload;
  do {
    preload.arm_deg = preload.arm_rate = 0;
    preload.Tick();
    assert(preload.applied.arm_mV == -1500);
    if (preload.now == 10) assert(preload.program.Info().left_mV == -3500);
  } while (preload.program.Info().step == 2 && preload.now < 1500);
  assert(preload.program.Info().step == 3 && preload.frame.position.left_deg < 0);
  const double deg_mm = 360 * 1.2 / (3.141592653589793 * 69.85);
  preload.arm_deg = -3.2;
  preload.arm_rate = 0;
  preload.frame.position.left_deg += 240 * deg_mm;
  preload.frame.position.right_deg += 150 * deg_mm;
  preload.Tick();
  assert(preload.applied.arm_mV < 0 && preload.applied.arm_mV > -1500);
  preload.frame.position.right_deg += 20 * deg_mm;
  preload.Tick();
  assert(preload.applied.arm_mV == 0 && preload.applied.arm_stop == manual::stopping::hold);
  preload.Run();
  assert(preload.program.Info().result == route_result::done && preload.arm_deg >= 50);
  robot timed;
  for (int i = 0; i <= 230; ++i) {
    timed.arm_deg = timed.arm_rate = 0;
    timed.Tick();
    assert(timed.applied.arm_mV == (i < 230 ? -1500 : 0));
  }
  assert(timed.program.Info().active && timed.program.Info().mechanisms.arm_timeouts == 0);
  assert(std::strcmp(timed.arm.LiftInfo().status, "LOW TIMER") == 0);
  robot disabled;
  disabled.Tick();
  disabled.Tick(false);
  assert(disabled.applied.arm_mV == 0 && disabled.program.Info().result == route_result::cancelled);
  scenario = 13;
  robot compressed;
  compressed.Tick();
  compressed.arm_deg = -3.2;
  compressed.Tick();
  assert(compressed.applied.arm_mV < 0 && compressed.applied.arm_mV > -600);
  assert(std::strcmp(compressed.arm.LiftInfo().status, "TOGGLE SOFT") == 0);
  compressed.arm_deg = -3.65;
  compressed.Tick();
  assert(compressed.applied.arm_mV == 0 && compressed.program.Info().active);
  assert(std::strcmp(compressed.arm.LiftInfo().status, "LOW PAUSE") == 0);
  compressed.arm_deg = -3.2;
  compressed.Tick();
  assert(compressed.applied.arm_mV == 0);
  compressed.arm_deg = -2.8;
  compressed.Tick();
  assert(compressed.applied.arm_mV < 0 && compressed.applied.arm_mV > -1500);
  compressed.arm_deg = -1.5;
  compressed.Tick();
  assert(compressed.applied.arm_mV == -1500);
  // 复现贴墙时的压缩量，下一条抬臂命令在下压时限内直接接管。
  while (compressed.now < 1500 && compressed.applied.arm_mV <= 0) {
    compressed.arm_deg = -3.2;
    compressed.arm_rate = 0;
    compressed.Tick();
  }
  assert(compressed.applied.arm_mV == 12000);
  compressed.Run();
  assert(compressed.program.Info().result == route_result::done && compressed.arm_deg >= 50);
  robot bottomed;
  bottomed.Tick();
  bottomed.arm_deg = -4.6;
  bottomed.Tick();
  assert(bottomed.applied.arm_mV == 0 && bottomed.applied.arm_stop == manual::stopping::hold);
  assert(bottomed.program.Info().active && bottomed.program.Info().left_mV == -3500 &&
         bottomed.program.Info().right_mV == -3500);
  bottomed.Run();
  assert(bottomed.program.Info().result == route_result::done && bottomed.arm_deg >= 50);
  robot overtravel;
  overtravel.Tick();
  overtravel.arm_deg = -6.2;
  overtravel.Tick();
  assert(overtravel.applied.arm_mV == 0 && overtravel.program.Info().result == route_result::error);
  robot takeover;
  while (takeover.now < 1500 && takeover.applied.arm_mV <= 0) {
    takeover.arm_deg = takeover.arm_rate = 0;
    takeover.Tick();
  }
  assert(takeover.applied.arm_mV == 12000 && takeover.arm.LiftInfo().target_deg == 50);
#endif
  std::puts(
      "Direct mechanisms passed: first-cycle close, imported sequence, overlap/join, limits, deadlines, "
      "faults and disable cancellation.");
}
