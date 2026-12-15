#include "autonomous.h"
#include <cassert>
#include <cstring>
#include <limits>
#include <cstdio>

// 所有路线工厂漏写最后的timeout都必须编译失败。
#ifdef MISSING_ROUTE_TIMEOUT
void MissingTimeout() {
  using namespace route;
#if MISSING_ROUTE_TIMEOUT == 0
  DriveStraight(100, 100);
#elif MISSING_ROUTE_TIMEOUT == 1
  Turn(90, 100);
#elif MISSING_ROUTE_TIMEOUT == 2
  TurnToHeading(90, 100);
#elif MISSING_ROUTE_TIMEOUT == 3
  DriveCorner(100, 90, 100, 100);
#elif MISSING_ROUTE_TIMEOUT == 4
  MoveToPoint(100, 100, 100, 100);
#elif MISSING_ROUTE_TIMEOUT == 5
  Swing(90, drive::pivot_side::left, 100);
#elif MISSING_ROUTE_TIMEOUT == 6
  Wait(100);
#elif MISSING_ROUTE_TIMEOUT == 7
  PushFor(100, 4);
#elif MISSING_ROUTE_TIMEOUT == 8
  DriveTurnDrive(100, 90, 100, turn_mode::rolling, 150, 100);
#elif MISSING_ROUTE_TIMEOUT == 9
  StartMechanism(mechanism::channel::arm, 1);
#elif MISSING_ROUTE_TIMEOUT == 10
  WaitMechanism(mechanism::channel::arm);
#elif MISSING_ROUTE_TIMEOUT == 11
  DriveStraightWithTrigger(100, 100, 50, mechanism::channel::arm, 1, 1000);
#elif MISSING_ROUTE_TIMEOUT == 12
  LiftTo(100);
#elif MISSING_ROUTE_TIMEOUT == 13
  ClawOpen(300, 12.0);
#elif MISSING_ROUTE_TIMEOUT == 14
  ClawClose(500, 12.0);
#elif MISSING_ROUTE_TIMEOUT == 15
  ReverseToPoint(100, 100, 100, 100);
#elif MISSING_ROUTE_TIMEOUT == 21
  PushForToggle(600, -3.5, 1.0, 200, 2300);
#elif MISSING_ROUTE_TIMEOUT == 22
  HoldArmDown();
#elif MISSING_ROUTE_TIMEOUT == 23
  TurnToGoal(542, 146, 212, 250);
#elif MISSING_ROUTE_TIMEOUT == 17
  DriveTurnDriveToPose(120, -35, 736, -350, -5, 150, 300, 350);
#elif MISSING_ROUTE_TIMEOUT == 20
  DriveTurnDriveToHeadingWithLift(-250, 90, 525, 150, 350, 0, 2000);
#elif MISSING_ROUTE_TIMEOUT == 19
  DriveTurnDriveToHeading(-300, 77, 600, 150, 400);
#elif MISSING_ROUTE_TIMEOUT == 18
  DriveTurnDriveToPose(893, 265, 77, 100, 400);
#else
  MoveToWaypoint(100, 100, 100, 100, 10);
#endif
}
#endif

static route::command requested = route::Wait(500, 100);
static bool test_retry = false;
static bool following_started = false;
void autonomous_program::RunRoutine() {
  if (test_retry) {
    RunRoute({route::Wait(20, 100), requested});
    return;
  }
  RunRoute({requested, route::Wait(0, 100)});
  if (info.step > 0)
    following_started = true;
}

void Check(const route::command& command, bool done, const char* status = "TIMEOUT",
           bool switch_stage = false) {
  requested = command;
  following_started = false;
  drive::straight_config s;
  s.motion.wheel_diameter_mm = 69.85;
  s.motion.motor_revs_per_wheel_rev = 1.2;
  s.left_forward.kS = 400;
  s.left_forward.kV = 16;
  s.left_forward.calibrated = true;
  s.right_forward = s.left_reverse = s.right_reverse = s.left_forward;
  drive::turn_config t;
  t.left_forward = t.right_forward = t.left_reverse = t.right_reverse = s.left_forward;
  t.settle_ms = t.rate_filter_ms = 0;
  drive::corner_config c;
  c.wheel_diameter_mm = 69.85;
  c.motor_revs_per_wheel_rev = 1.2;
  c.track_width_mm = 325;
  c.left_forward = c.right_forward = c.left_reverse = c.right_reverse = s.left_forward;
  autonomous_program p;
  p.Configure(s, t, c);
  drive::straight_feedback f;
  f.position.valid = f.velocity.valid = f.motors_online = f.inertial_ready = f.stopped = true;
  for (int tick = 0; tick <= 100 && !p.Info().finished; ++tick) {
    if (switch_stage && tick >= 3)
      f.heading_deg = command.kind == route::action::point ? 45 : 90;
    f.velocity.time_ms = tick * 20;
    f.velocity.sequence++;
    drive::pose pose;
    pose.valid = true;
    pose.heading_deg = f.heading_deg;  // 模拟IMU转向时，位姿朝向也必须同步。
    pose.time_ms = tick * 20;
    p.ObservePose(pose);
    p.Update(true, f, tick * 20);
  }
  if (std::strcmp(p.Info().status, done ? "DONE" : status)) {
    std::printf("Timeout test got %s, expected %s\n", p.Info().status, done ? "DONE" : status);
    std::fflush(stdout);
  }
  assert(p.Info().finished && p.Info().result == (done ? route_result::done : route_result::error));
  assert(std::strcmp(p.Info().status, done ? "DONE" : status) == 0);
  assert(p.Info().left_mV == 0 && p.Info().right_mV == 0);
  assert(following_started == done);
  if (switch_stage)
    assert(p.Info().motion == autonomous_motion::straight);
  if (!done && !std::strcmp(status, "TIMEOUT"))
    assert(p.Info().time_ms == command.timeout_ms);
}

// 等待动作先启动，使下一条直行在测速仍显示移动时进入正常路线入口。
static void CheckMovingRetry(int budget, int stop_at, int offline_at, int finish_at, const char* status) {
  test_retry = true;
  requested = route::DriveStraight(100, 100, budget);
  autonomous_program p;
  drive::straight_config settings;
  settings.motion.wheel_diameter_mm = 69.85;
  settings.left_forward.calibrated = true;
  settings.left_forward.kV = 16;
  settings.right_forward = settings.left_reverse = settings.right_reverse = settings.left_forward;
  p.Configure(settings, drive::turn_config());
  drive::straight_feedback frame;
  frame.inertial_ready = frame.position.valid = frame.velocity.valid = true;
  for (int t = 0; t <= finish_at; t += 20) {
    frame.stopped = t == 0 || t >= stop_at;
    frame.motors_online = t < offline_at;
    frame.velocity.time_ms = t;
    ++frame.velocity.sequence;
    p.Update(true, frame, t);
    if (t >= 20 && t < stop_at && t < finish_at) {
      if (std::strcmp(p.Info().status, "WAIT STOP"))
        std::fprintf(stderr, "Expected WAIT STOP at %d ms, got %s\n", t, p.Info().status);
      assert(!std::strcmp(p.Info().status, "WAIT STOP"));
      assert(p.Info().left_mV == 0 && p.Info().right_mV == 0);
    }
    if (t == stop_at && t < finish_at)
      assert(p.Info().active && p.Info().motion == autonomous_motion::straight && !p.Info().waiting);
    assert(p.Info().finished == (t == finish_at));
  }
  assert(!std::strcmp(p.Info().status, status));
  test_retry = false;
}

static void CheckGoal(double x, double y, double heading, route::command cmd, double expected,
                      bool valid = true, double age_ms = 0) {
  requested = cmd;
  drive::straight_config s;
  s.motion.wheel_diameter_mm = 69.85;
  s.motion.motor_revs_per_wheel_rev = 1.2;
  s.left_forward.kS = 400;
  s.left_forward.kV = 16;
  s.left_forward.calibrated = true;
  s.right_forward = s.left_reverse = s.right_reverse = s.left_forward;
  autonomous_program p;
  p.Configure(s);
  drive::straight_feedback f;
  f.position.valid = f.velocity.valid = f.motors_online = f.inertial_ready = f.stopped = true;
  f.heading_deg = heading;
  f.velocity.time_ms = 500;
  f.velocity.sequence = 1;
  drive::pose pos;
  pos.x_mm = x;
  pos.y_mm = y;
  pos.heading_deg = heading;
  pos.valid = valid;
  pos.time_ms = 500 - age_ms;
  p.ObservePose(pos);
  p.Update(true, f, 500);
  assert(p.Info().active && p.Info().motion == autonomous_motion::turn);
  assert(std::fabs(p.Info().turn.target_deg - expected) < .001);
}

int main() {
  using namespace route;
  const auto second = TurnToGoal(542, 146, 212, 250, 3000);
  CheckGoal(951, 357, 75, second, 207.28887);
  CheckGoal(819, 688, 54, TurnToGoal(564, 64, -110, 250, 3000), -112.22757);
  CheckGoal(951, 357, 75, second, 212, false);
  CheckGoal(951, 357, 75, second, 212, true, 201);
  CheckGoal(542, 146, 75, second, 212);
  CheckGoal(542, 500, 75, second, 212);
  CheckGoal(0, 0, 350, TurnToGoal(100, 0, 358, 250, 3000), 360);
  CheckMovingRetry(120, 80, 1000, 140, "TIMEOUT");
  CheckMovingRetry(120, 1000, 1000, 140, "TIMEOUT");
  CheckMovingRetry(1000, 1000, 1000, 420, "MOVING");
  CheckMovingRetry(1000, 1000, 60, 60, "MOTOR OFF");
  Check(DriveStraight(100, 100, 100), false);
  Check(Turn(90, 100, 100), false);
  Check(TurnToHeading(90, 100, 100), false);
  Check(TurnToGoal(0, 200, 90, 100, 100), false);
  Check(DriveCorner(100, 90, 100, 100, 100), false);
  Check(MoveToPoint(100, 100, 100, 100, 100), false);
  Check(MoveToWaypoint(100, 100, 100, 100, 10, 100), false);
  Check(Swing(90, drive::pivot_side::left, 100, 100), false);
  Check(DriveTurnDrive(100, 90, 100, turn_mode::stop, 150, 100, 100), false);
  Check(DriveTurnDrive(100, 90, 100, turn_mode::rolling, 150, 100, 100), false);
  Check(DriveTurnDriveToPose(120, -35, 736, -350, -5, 150, 300, 350, 100), false);
  Check(DriveTurnDriveToPose(120, -5, 736, -350, -5, 150, 300, 350, 100), false, "ROLL GEOMETRY");
  Check(DriveTurnDriveToHeading(-300, 77, 600, 150, 400, 100), false);
  Check(DriveTurnDriveToPose(893, 265, 77, 100, 400, 100), false);
  Check(DriveTurnDriveToPose(-50, 20, 0, 100, 400, 100), false, "ROLL GEOMETRY");
  Check(PushFor(500, 4, 100), false);
  Check(Wait(500, 100), false);
  Check(MoveToPoint(100, 100, 100, 100, 200), false, "TIMEOUT", true);
  Check(DriveTurnDrive(0, 90, 100, turn_mode::stop, 150, 100, 200), false, "TIMEOUT", true);
  Check(Wait(100, 100), true);  // 等待恰好达到期限时允许正常完成。
  Check(Wait(0, 100), true);
  Check(DriveStraight(0, 100, 100), true);
  for (double invalid :
       {0., -1., std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()})
    Check(Wait(0, invalid), false, "TIMEOUT CONFIG");
  std::puts(
      "Route timeout checks passed: all actions, exact cutoff, no following motion, Wait boundary and "
      "invalid budgets.");
}
