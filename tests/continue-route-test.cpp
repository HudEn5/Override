#include "autonomous.h"
#include "mechanisms.h"
#include <cassert>
#include <cstdio>
#include <limits>

enum class trial { spike, sensor, claw, drive, clock, cancel, disable, contact };
static trial mode;

void autonomous_program::RunRoutine() {
  using namespace route;
  using mechanism::channel;
  if (mode == trial::drive) {
    RunRoute({Wait(20, 100), MoveToPoint(100, 100, 100, 100, 400),
              PushFor(200, 3, 100), PushFor(60, -3, 600), ClawOpen(60, 4, 300)});
  } else if (mode == trial::claw) {
    RunRoute({ClawClose(500, 12, 1000), WaitMechanism(channel::claw, 40), PushFor(100, 3, 500),
              ClawOpen(60, 4, 300), WaitMechanism(channel::claw, 100)});
  } else if (mode == trial::contact) {
    RunRoute({PushForToggle(300, -3.5, 1.5, 200, 1000, 900), ClawOpen(60, 4, 300)});
  } else {
    RunRoute({ClawClose(40, 12, 4, 500), LiftTo(45, 700), PushFor(200, 3, 600),
              WaitMechanism(channel::arm, 500), ClawOpen(60, 4, 300), LiftTo(0, 500),
              WaitMechanism(channel::arm, 500)});
  }
}

static void Check(trial which) {
  mode = which;
  autonomous_program p(route::fault_policy::continue_route);
  drive::straight_config config;
  config.motion.wheel_diameter_mm = 69.85;
  config.motion.motor_revs_per_wheel_rev = 1.2;
  p.Configure(config);
  mechanisms::lift_adapter arm;
  mechanisms::claw_adapter claw(1);
  assert(p.BindMechanism(mechanism::channel::arm, arm));
  assert(p.BindMechanism(mechanism::channel::claw, claw));
  mechanisms::feedback a;
  a.arm_online = a.arm_valid = true;
  arm.Observe(a, false, 0);
  drive::straight_feedback f;
  f.position.valid = f.velocity.valid = f.motors_online = f.inertial_ready = f.stopped = true;
  bool reverse = false, opened = false, raised = false;
  for (int ms = 10; ms < 2000 && !p.Info().finished; ms += 10) {
    const bool allowed = mode != trial::disable || ms < 50;
    const bool spike = (mode == trial::spike && ms == 10) || (mode == trial::sensor && ms <= 140);
    a.right_deg_s = spike ? -6444.6 : 0;
    if (mode == trial::spike && ms > 40)
      a.left_deg = a.right_deg = ms < 350 ? 45 : 0;
    if (mode == trial::contact)
      a.arm_online = false;
    arm.Observe(a, allowed, ms);
    claw.Observe(true, allowed, ms);
    ++f.velocity.sequence;
    f.velocity.time_ms = ms;
    if (mode == trial::cancel && ms == 50)
      p.CancelRoutine();
    p.Update(allowed, f, mode == trial::clock && ms == 50 ? std::numeric_limits<double>::quiet_NaN() : ms);
    const auto& r = p.Info();
    manual::output out;
    p.ApplyMechanisms(out);
    reverse |= r.left_mV < 0;
    opened |= out.claw_mV < 0;
    raised |= out.arm_mV > 0;
    if (spike)
      assert(!out.arm_mV);
    if (mode == trial::sensor && ms == 120) {
      assert(r.active && r.left_mV == 3000 && out.claw_mV == 4000 && !out.arm_mV);
      assert(r.warning_count == 1 && r.LastWarning().step == 1);
      assert(!std::strcmp(r.LastWarning().reason, "ARM SENSOR"));
    }
    if (mode == trial::clock && ms == 50)
      assert(r.active && !r.left_mV && !out.claw_mV && !out.arm_mV);
    if (r.finished)
      assert(!r.left_mV && !r.right_mV && !out.claw_mV && !out.arm_mV);
  }
  const auto& end = p.Info();
  assert(end.finished);
  if (mode == trial::cancel || mode == trial::disable) {
    assert(end.result == route_result::cancelled && !opened);
    return;
  }
  assert(end.result == route_result::done && opened);
  if (mode == trial::spike)
    assert(!end.warning_count && raised);
  else
    assert(end.warning_count && !std::strcmp(end.status, "DONE WARN"));
  if (mode == trial::drive)
    assert(reverse && end.step == 5 && end.warning_count == 2);
  if (mode == trial::contact)
    assert(reverse && end.step == 2);
  if (mode == trial::sensor)
    assert(end.step == 7 && end.warning_count == 1 && end.mechanisms.channels[0].feedback.state == drive::motion_state::done);
}

int main() {
  for (trial which : {trial::spike, trial::sensor, trial::claw, trial::drive, trial::clock, trial::cancel,
                      trial::disable, trial::contact})
    Check(which);
  std::puts("Route continued after isolated faults; manual cancel and disable stopped all outputs.");
}
