#include "control-config.h"
#include "robot-config.h"
#include "runtime-info.h"

namespace {
runtime_info latest;
vex::mutex snapshot_mutex;
constexpr double PICKUP_INTERVAL_MS = 200;
constexpr unsigned PICKUP_CAPACITY = 8;
pickup_sample pickups[PICKUP_CAPACITY];
unsigned head = 0, count = 0;

// 只有主循环累积窗口。发送线程从短队列取副本，序号跳变可识别漏包。
struct pickup_recorder {
  pickup_sample window;
  double last_sample = -1;
  unsigned run = 0, sequence = 0;
  bool pending = false, wall_push = false;

  void Flush() {
    if (!pending)
      return;
    window.sequence = ++sequence;
    snapshot_mutex.lock();
    if (count == PICKUP_CAPACITY) {
      head = (head + 1) % PICKUP_CAPACITY;
      --count;
    }
    pickups[(head + count++) % PICKUP_CAPACITY] = window;
    snapshot_mutex.unlock();
    last_sample = window.time_ms;
    window = pickup_sample();
    pending = false;
  }
  void Observe(const runtime_info& info) {
    const auto& a = info.automatic;
    if (!info.telemetry || !info.local_selection || a.run != run) {
      if (run) {
        snapshot_mutex.lock();
        head = count = 0;
        snapshot_mutex.unlock();
        *this = pickup_recorder();
      }
      if (!info.telemetry || !info.local_selection)
        return;
      run = a.run;
    }
    const auto& arm = a.mechanisms.channels[static_cast<int>(mechanism::channel::arm)];
    const auto& claw = a.mechanisms.channels[static_cast<int>(mechanism::channel::claw)];
    const bool low = arm.claimed && arm.action.hold_zero;
    const bool slow = a.motion == autonomous_motion::straight && a.approach.step == a.step &&
                      a.approach.elapsed_ms > 0 && !a.approach.finished;
    const bool departing = wall_push && low && a.motion != autonomous_motion::push;
    wall_push = a.active && low && a.motion == autonomous_motion::push;
    const bool closing = claw.claimed && claw.action.kind == mechanism::operation::claw_close &&
                         claw.started_ms == a.time_ms;
    const bool track = a.active && a.run && (low || slow || closing);
    if (!track || (pending && window.step != a.step))
      Flush();
    if (!track) {
      last_sample = -1;
      return;
    }
    pending = true;
    window.run = run;
    window.step = a.step;
    window.time_ms = a.time_ms;
    window.pose = info.pose;
    window.event = closing ? 2 : departing ? 1 : 0;
    window.min_arm_mV = std::min(window.min_arm_mV, info.output.arm_mV);
    const auto& lift = info.lift;
    if (lift.homed && lift.feedback_valid) {
      window.left = lift.left_deg;
      window.right = lift.right_deg;
      if (!window.samples || std::max(window.left, window.right) > std::max(window.peak_left, window.peak_right))
        window.peak_ms = a.time_ms;
      if (!window.samples || window.left > window.peak_left) window.peak_left = window.left;
      if (!window.samples || window.right > window.peak_right) window.peak_right = window.right;
      ++window.samples;
    }
    if (window.event || last_sample < 0 || a.time_ms - last_sample >= PICKUP_INTERVAL_MS)
      Flush();
  }
};
}
void PublishRuntimeInfo(const runtime_info& value) {
  static pickup_recorder recorder;
  recorder.Observe(value);
  snapshot_mutex.lock();
  latest = value;
  snapshot_mutex.unlock();
}
bool PopPickupSample(pickup_sample& value) {
  snapshot_mutex.lock();
  const bool available = count != 0;
  if (available) {
    value = pickups[head];
    head = (head + 1) % PICKUP_CAPACITY;
    --count;
  }
  snapshot_mutex.unlock();
  return available;
}
runtime_info ReadRuntimeInfo() {
  snapshot_mutex.lock();
  const runtime_info value = latest;
  snapshot_mutex.unlock();
  return value;
}

runtime::teach_packet ReadTeachPacket() {
  snapshot_mutex.lock();
  const auto packet = latest.teaching.packet;
  snapshot_mutex.unlock();
  return packet;
}
