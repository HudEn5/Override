#include "runtime-info.h"
#include <atomic>
#include <cassert>
#include <cstdio>
#include <thread>

static void CheckPickup() {
  runtime_info v;
  auto& a = v.automatic;
  auto& arm = a.mechanisms.channels[0];
  auto& claw = a.mechanisms.channels[1];
  v.telemetry = v.local_selection = a.active = true;
  v.lift.homed = v.lift.feedback_valid = v.pose.valid = true;
  a.run = 1;
  a.step = 11;
  a.motion = autonomous_motion::push;
  arm.claimed = arm.action.hold_zero = true;
  pickup_sample p;
  for (int ms = 0; ms <= 200; ms += 10) {
    a.time_ms = ms;
    v.lift.left_deg = ms == 80 ? 3.8 : .2;
    v.lift.right_deg = ms == 90 ? 2.4 : .4;
    v.output.arm_mV = ms == 100 ? -650 : 0;
    PublishRuntimeInfo(v);
  }
  assert(PopPickupSample(p) && p.sequence == 1 && p.time_ms == 0);
  assert(PopPickupSample(p) && p.sequence == 2 && p.time_ms == 200 && p.samples == 20);
  assert(p.peak_left == 3.8 && p.peak_right == 2.4 && p.peak_ms == 80 && p.min_arm_mV == -650);
  assert(p.left == .2 && p.right == .4 && !PopPickupSample(p));
  a.motion = autonomous_motion::rolling;
  a.step = 12;
  a.time_ms = 210;
  v.pose.heading_deg = -47.41;
  PublishRuntimeInfo(v);
  assert(PopPickupSample(p) && p.event == 1 && p.time_ms == 210 && p.pose.heading_deg == -47.41);
  arm.action.hold_zero = false;
  a.motion = autonomous_motion::straight;
  a.approach.step = a.step = 27;
  a.approach.elapsed_ms = 10;
  a.time_ms = 220;
  v.lift.feedback_valid = false;
  PublishRuntimeInfo(v);
  a.step = 31;
  a.motion = autonomous_motion::turn;
  a.time_ms = claw.started_ms = 230;
  claw.claimed = true;
  claw.action.kind = mechanism::operation::claw_close;
  v.pose.x_mm = 772;
  v.lift.feedback_valid = true;
  PublishRuntimeInfo(v);
  assert(PopPickupSample(p) && p.step == 27 && !p.samples && !p.event);
  assert(PopPickupSample(p) && p.event == 2 && p.time_ms == 230 && p.pose.x_mm == 772 && p.samples == 1);
  assert(!PopPickupSample(p));
  a.time_ms = claw.started_ms = 240;
  PublishRuntimeInfo(v);
  v.telemetry = false;
  PublishRuntimeInfo(v);
  assert(!PopPickupSample(p));
  v.telemetry = true;
  v.local_selection = false;
  PublishRuntimeInfo(v);
  assert(!PopPickupSample(p));
}

int main() {
  CheckPickup();
  std::atomic<bool> finished(false);
  std::atomic<unsigned int> reads(0);
  const auto reader = [&] {
    do {
      const auto value = ReadRuntimeInfo();
      if (value.configured) {
        assert(value.output.left_mV == static_cast<int>(value.tick));
        assert(value.output.right_mV == -static_cast<int>(value.tick));
        assert(value.dt == value.tick * 0.5 && value.test.request_deg == value.tick + 1.0);
        assert(value.test.corner.distance_mm == value.tick * 2.0);
        assert(value.pose.x_mm == value.tick * 5.0 && value.pose.y_mm == -(value.tick * 2.0));
        assert(value.pose.heading_deg == value.tick * .25 && value.pose.valid && !value.pose.needs_reset);
        const auto& arm = value.automatic.mechanisms.channels[0];
        assert(arm.claimed && arm.preset == static_cast<int>(value.tick));
        assert(arm.started_ms == value.tick * 3.0 &&
               arm.feedback.command.motor_mV == static_cast<int>(value.tick % 12001));
        assert(value.lift.target_deg == value.tick * 6.0 && value.lift.left_deg == value.tick * 2.0);
        assert(value.claw.duration_ms == value.tick * 7.0 && value.claw.elapsed_ms == value.tick * 4.0);
#if BARTMOSS_CALIBRATION
        assert(value.calibration.target_rpm == value.tick * 3.0);
#endif
#if BARTMOSS_HIGH_SPEED
        assert(value.tuning.peak_rpm == value.tick * 4.0);
#endif
        reads++;
      }
    } while (!finished.load());
  };
  std::thread one(reader), two(reader);
  for (unsigned int i = 1; i <= 30000; ++i) {
    runtime_info value;
    value.configured = true;
    value.tick = i;
    value.output.left_mV = i;
    value.output.right_mV = -static_cast<int>(i);
    value.dt = i * 0.5;
    value.test.request_deg = i + 1.0;
    value.test.corner.distance_mm = i * 2.0;
    value.pose.x_mm = i * 5.0;
    value.pose.y_mm = -static_cast<double>(i) * 2;
    value.pose.heading_deg = i * .25;
    value.pose.valid = true;
    auto& arm = value.automatic.mechanisms.channels[0];
    arm.claimed = true;
    arm.preset = static_cast<int>(i);
    arm.started_ms = i * 3.0;
    arm.feedback.command.motor_mV = i % 12001;
    value.lift.target_deg = i * 6.0;
    value.lift.left_deg = i * 2.0;
    value.claw.duration_ms = i * 7.0;
    value.claw.elapsed_ms = i * 4.0;
#if BARTMOSS_CALIBRATION
    value.calibration.target_rpm = i * 3.0;
#endif
#if BARTMOSS_HIGH_SPEED
    value.tuning.peak_rpm = i * 4.0;
#endif
    PublishRuntimeInfo(value);
  }
  finished.store(true);
  one.join();
  two.join();
  assert(reads.load() > 0);
  std::puts(
      "Runtime snapshot checks passed: one publisher, two readers, coherent multi-field copies under a "
      "shared mutex.");
}
