#include "autonomous.h"
#include <cassert>
#include <cstdio>

enum class trial { contact, record, coast, stationary, one_side, duplicate, far, angle, lost, plain, cancel, wrap };
static trial mode;

void autonomous_program::RunRoutine() {
  using namespace route;
  auto push = PushFor(600, -3.5, 3000);
  if (mode == trial::record)
    push = AtRearWall(push, -42, -99, wall_mode::record_only);
  else if (mode != trial::plain)
    push = AtRearWall(push, -42, -99);
  if (mode == trial::contact || mode == trial::wrap || mode == trial::record)
    RunRoute({push, DriveTurnDriveToPose(120, -35, 755.924, -351.743, -5, 150, 300, 350, 13000)},
             pace::sprint);
  else
    RunRoute({push, Wait(200, 1000)}, pace::sprint);
}

static bool Near(double a, double b) { return std::fabs(a - b) < 1e-6; }

static void Check(trial scenario, const char* expected) {
  mode = scenario;
  drive::straight_config s;
  s.motion.wheel_diameter_mm = 69.85;
  s.motion.motor_revs_per_wheel_rev = 1.2;
  s.left_forward.kS = 400;
  s.left_forward.kV = 16;
  s.left_forward.calibrated = true;
  s.left_reverse = s.right_forward = s.right_reverse = s.left_forward;
  drive::corner_config c;
  c.wheel_diameter_mm = 69.85;
  c.motor_revs_per_wheel_rev = 1.2;
  c.track_width_mm = 325;
  c.left_forward = c.left_reverse = c.right_forward = c.right_reverse = s.left_forward;
  auto t = config::AutoTurnControl(drive::turn_config());
  t.left_forward = t.left_reverse = t.right_forward = t.right_reverse = s.left_forward;
  autonomous_program p;
  p.Configure(config::AutoStraightControl(s), t, config::RouteCornerControl(c));
  drive::odometry odom;
  assert(odom.Configure(69.85, 1.2, 325));
  const double h = mode == trial::angle ? -50 : mode == trial::wrap ? 316.54 : -43.46;
  const double x = mode == trial::far ? -165.5 : -65.5;
  const double rad = 3.14159265358979323846 / 180;
  // 使倒退完成时落到实测离墙点；惯导与车体坐标允许不同零点。
  const double travel = mode == trial::stationary ? 0 : 120;
  assert(odom.SetPose(x + travel * std::cos(h * rad), 86.9 + travel * std::sin(h * rad), h));
  drive::straight_feedback f;
  f.position.valid = f.velocity.valid = f.inertial_ready = f.motors_online = true;
  f.heading_deg = h + .1;
  for (int ms = 0; ms <= 820; ms += 20) {
    const bool moving = ms > 0 && ms < 600 && mode != trial::stationary;
    if (mode != trial::duplicate || ms < 560 || ms >= 600) {
      f.velocity.sequence++;
      f.velocity.time_ms = ms;
      f.velocity.left_rpm = moving && (ms < 400 || mode == trial::coast ||
                                      (mode == trial::duplicate && ms < 540)) ? -100 : 0;
      f.velocity.right_rpm = moving && mode == trial::one_side ? -100 : f.velocity.left_rpm;
    }
    f.stopped = !f.velocity.left_rpm && !f.velocity.right_rpm;
    f.position.left_deg = f.position.right_deg =
        -travel * std::min(ms, 400) / 400 * 360 * 1.2 / (69.85 * 3.141592653589793);
    odom.Update(f.position.left_deg, f.position.right_deg, f.heading_deg, ms, mode != trial::lost || ms < 560);
    p.UpdateWithOdometry(mode != trial::cancel || ms < 580, f, ms, odom);
    if (p.Info().step == 1)
      break;
    assert(!p.Info().wall.result);
  }
  const auto& w = p.Info().wall;
  if (mode != trial::cancel)
    assert(p.Info().step == 1 && p.Info().active);
  if (expected)
    assert(w.result && std::strcmp(w.result, expected) == 0);
  else
    assert(!w.result);
  if (mode != trial::contact && mode != trial::wrap && mode != trial::record) {
    assert(Near(odom.Info().x_mm, x) && Near(odom.Info().heading_deg, h));
    assert(odom.Info().needs_reset == (mode == trial::lost));
    return;
  }
  const double nx = std::cos(-42 * rad), ny = std::sin(-42 * rad);
  const double target = mode == trial::wrap ? 318 : -42;
  assert(Near(w.candidate.x_mm * nx + w.candidate.y_mm * ny, -99));
  assert(Near(-w.candidate.x_mm * ny + w.candidate.y_mm * nx, -x * ny + 86.9 * nx));
  assert(Near(w.candidate.heading_deg, target) && Near(w.candidate.time_ms, 600));
  assert(Near(w.before.x_mm, x) && Near(w.before.y_mm, 86.9) && Near(w.before.heading_deg, h));
  const auto& expected_pose = mode == trial::record ? w.before : w.candidate;
  const double expected_heading = mode == trial::record ? f.heading_deg : target;
  assert(Near(odom.Info().x_mm, expected_pose.x_mm) && Near(odom.Info().y_mm, expected_pose.y_mm));
  assert(Near(odom.Info().heading_deg, expected_pose.heading_deg));
  assert(Near(p.Info().rolling.angle_deg, expected_heading));
  f.heading_deg += .2;
  f.velocity.time_ms = 620;
  ++f.velocity.sequence;
  odom.Update(f.position.left_deg, f.position.right_deg, f.heading_deg, 620, true);
  p.UpdateWithOdometry(true, f, 620, odom);
  assert(Near(odom.Info().heading_deg, expected_pose.heading_deg + .2));
  assert(Near(p.Info().rolling.angle_deg, expected_heading + .2));
  assert(Near(odom.Info().x_mm, expected_pose.x_mm) && Near(odom.Info().y_mm, expected_pose.y_mm));
}

int main() {
  Check(trial::contact, "OK");
  Check(trial::record, "LOG_ONLY");
  Check(trial::wrap, "OK");
  Check(trial::coast, "NO_CONTACT");
  Check(trial::stationary, "NO_CONTACT");
  Check(trial::one_side, "NO_CONTACT");
  Check(trial::duplicate, "NO_CONTACT");
  Check(trial::far, "OUTLIER");
  Check(trial::angle, "OUTLIER");
  Check(trial::lost, "POSE");
  Check(trial::plain, nullptr);
  Check(trial::cancel, nullptr);
  std::puts("Rear wall pose checks passed.");
}
