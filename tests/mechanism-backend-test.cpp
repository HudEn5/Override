#include "mechanisms.h"
#include <cassert>
#include <cstring>
#include <limits>

using drive::motion_state;
using mechanism::channel;
using mechanisms::preset::lift_raised;
using mechanisms::preset::lift_start;

static mechanisms::feedback Frame(double left = 80, double right = -25) {
  mechanisms::feedback frame;
  frame.arm_online = frame.arm_valid = frame.claw_online = true;
  frame.left_deg = left;
  frame.right_deg = right;
  return frame;
}

int main() {
  // 两侧速度不能相互抵消。单侧快速下行时提前减力，静止后重新按实际余量给电。
  mechanisms::lift_controller toggle;
  toggle.observe(Frame(0, 0), true, 0);
  assert(toggle.zero_here(true));
  assert(toggle.LiftTo(0, 2300, false, true, 1500));
  assert(toggle.info().left_mV == -1500 && toggle.info().right_mV == -1500);
  auto down = Frame(-1.5, -1.5);
  down.left_deg_s = 40;
  down.right_deg_s = -40;
  toggle.observe(down, true, 10);
  assert(toggle.info().left_mV == -750 && toggle.info().right_mV == -750);
  down.left_deg_s = -55;
  down.right_deg_s = 55;
  toggle.observe(down, true, 20);
  assert(toggle.info().left_mV == 0 && toggle.info().right_mV == 0 && toggle.busy());
  toggle.observe(Frame(-3.2, -2), true, 30);
  assert(toggle.info().left_mV == -600 && toggle.info().right_mV == -600);
  toggle.observe(Frame(-2.6, -2.6), true, 40);
  assert(toggle.info().left_mV == -1500 && toggle.info().right_mV == -1500);
  // 两次实车记录中的低位只暂停预紧，任一侧未回弹到恢复点就不补压。
  toggle.observe(Frame(-2.6, -4.6), true, 50);
  assert(toggle.busy() && toggle.info().left_mV == 0 && toggle.info().right_mV == 0);
  toggle.observe(Frame(-3.8, -3.6), true, 60);
  assert(toggle.busy() && toggle.info().left_mV == 0 && toggle.info().right_mV == 0);
  toggle.observe(Frame(-3.1, -2.9), true, 70);
  assert(toggle.info().left_mV == 0);
  toggle.observe(Frame(-3, -2.9), true, 80);
  assert(toggle.info().left_mV == -900 && toggle.info().right_mV == -900);
  toggle.observe(Frame(-6, -4), true, 90);
  assert(toggle.busy() && toggle.info().left_mV == 0);
  toggle.ReleasePreload();
  auto released = toggle;
  released.observe(Frame(-6.1, -4), true, 100);
  assert(!std::strcmp(released.info().status, "POSITION LIMIT"));
  assert(toggle.LiftTo(50, 4000) && toggle.info().left_mV > 0);
  toggle.observe(Frame(0, 0), true, 100);
  assert(toggle.busy());
  toggle.observe(Frame(-2.2, 0), true, 110);
  assert(!std::strcmp(toggle.info().status, "POSITION LIMIT"));
  toggle.cancel();
  assert(!toggle.LiftTo(0, 2300, false, true, 1501));

  mechanisms::arm_tuning_test tuning(4000, 8000, 2500, 65, 800);
  mechanisms::lift_info tuning_position;
  tuning_position.homed = true;
  tuning_position.left_deg = tuning_position.right_deg = 20;
  manual::input tuning_input;
  manual::output tuning_output;
  tuning_input.arm_up = true;
  tuning.Update(true, tuning_input, Frame(), tuning_position, 0, tuning_output);
  assert(tuning_output.arm_mV == 0);  // 进入测试档时已经按住 R1，须先松开。
  tuning_input.arm_up = false;
  tuning_input.test_next = true;
  assert(tuning.Update(true, tuning_input, Frame(), tuning_position, 10, tuning_output).up_mV == 5000);
  assert(tuning.Update(true, tuning_input, Frame(), tuning_position, 20, tuning_output).up_mV == 5000);
  tuning_input.arm_up = true;
  tuning.Update(true, tuning_input, Frame(), tuning_position, 30, tuning_output);
  assert(tuning_output.arm_mV == 5000);
  tuning.Update(true, tuning_input, Frame(), tuning_position, 830, tuning_output);
  assert(tuning_output.arm_mV == 0);
  tuning.Update(true, tuning_input, Frame(), tuning_position, 840, tuning_output);
  assert(tuning_output.arm_mV == 0);  // 持续按住到时间，也只允许一次脉冲。
  tuning_input.arm_up = false;
  tuning.Update(true, tuning_input, Frame(), tuning_position, 850, tuning_output);
  tuning_input.arm_down = true;
  tuning.Update(true, tuning_input, Frame(), tuning_position, 860, tuning_output);
  assert(tuning_output.arm_mV == -2500);
  tuning_position.left_deg = 0;
  tuning.Update(true, tuning_input, Frame(), tuning_position, 870, tuning_output);
  assert(tuning_output.arm_mV == 0 && tuning_output.arm_stop == manual::stopping::hold);

  // 启动零点允许两电机原始读数不同；菜单期间只观察，不发运动输出。
  mechanisms::lift_adapter lift;
  auto frame = Frame();
  lift.Observe(frame, false, 0);
  assert(lift.LiftInfo().homed && lift.LiftInfo().position_deg() == 0);
  assert(lift.Info().command.motor_mV == 0);
  assert(!lift.Start(lift_raised, 3000, 0));
  lift.Observe(frame, true, 10);
  assert(lift.Start(lift_raised, 3000, 10));
  assert(lift.Info().command.motor_mV == 12000);
  frame = Frame(320, 215);
  for (int now = 20; now <= 220; now += 10) {
    lift.Observe(frame, true, now);
    lift.Update(now);
  }
  assert(lift.Info().state == motion_state::done);
  assert(lift.LiftInfo().position_deg() == 240);
  assert(lift.Info().command.motor_mV == 0);
  assert(lift.Info().command.stop == manual::stopping::hold);
  lift.Cancel();
  assert(lift.Start(lift_start, 3000, 220));
  assert(lift.Info().command.motor_mV == -2500);
  lift.Cancel();
  assert(lift.Info().command.motor_mV == 0);

  // 已完成后仍检查离线；恢复连接不能重新把高处设为零点。
  mechanisms::lift_adapter disconnected;
  disconnected.Observe(Frame(), true, 0);
  assert(disconnected.Start(lift_raised, 3000, 0));
  auto bad = Frame();
  bad.arm_online = false;
  disconnected.Observe(bad, true, 10);
  disconnected.Update(10);
  assert(disconnected.Info().state == motion_state::error);
  assert(disconnected.Info().command.motor_mV == 0);
  disconnected.Observe(Frame(200, 200), true, 20);
  assert(!disconnected.LiftInfo().homed);
  assert(!disconnected.Start(lift_raised, 3000, 20));

  // 手臂保持时，单帧速度突刺不会让后台调度报错或丢掉零位。
  mechanisms::lift_adapter holding;
  mechanism::scheduler held_schedule;
  assert(held_schedule.Bind(channel::arm, holding));
  holding.Observe(Frame(), true, 0);
  assert(held_schedule.Start(channel::arm, lift_start, 1000, 0));
  for (int now = 10; now <= 200; now += 10) {
    holding.Observe(Frame(), true, now);
    assert(held_schedule.Update(now));
  }
  assert(held_schedule.Done(channel::arm));
  auto speed_spike = Frame();
  speed_spike.left_deg_s = 800;
  holding.Observe(speed_spike, true, 210);
  assert(held_schedule.Update(210) && held_schedule.Done(channel::arm));
  assert(holding.LiftInfo().homed && holding.Info().command.motor_mV == 0);
  holding.Observe(Frame(), true, 220);
  assert(held_schedule.Update(220) && holding.LiftInfo().homed);

  // 升降中坏帧立即撤压，有效数据恢复后继续。连续坏帧超过窗口才报故障。
  // 放宽到位容差时，任一侧超出独立的 2° 行程余量仍必须撤压。
  mechanisms::lift_config wide_window;
  wide_window.tolerance_deg = 5;
  for (double pos : {-2.1, 602.1}) {
    mechanisms::lift_controller limited;
    limited.configure(wide_window);
    limited.observe(Frame(0, 0), true, 0);
    assert(limited.zero_here(true) && limited.LiftTo(45, 3000));
    limited.observe(Frame(pos, 0), true, 10);
    assert(!std::strcmp(limited.info().status, "POSITION LIMIT"));
    assert(limited.info().left_mV == 0 && limited.info().right_mV == 0);
  }
  mechanisms::lift_controller moving;
  moving.observe(Frame(), true, 0);
  assert(moving.zero_here(true) && moving.LiftTo(45, 4000));
  moving.observe(speed_spike, true, 10);
  assert(moving.busy() && moving.info().left_mV == 0 && !std::strcmp(moving.info().status, "ARM WAIT"));
  assert(!std::strcmp(moving.info().sensor_fault, "L SPEED RANGE"));
  moving.observe(Frame(), true, 20);
  assert(moving.busy() && moving.info().left_mV > 0 && !moving.info().sensor_fault);
  for (int now = 30; now < 130; now += 10) {
    moving.observe(speed_spike, true, now);
    assert(moving.busy() && moving.info().left_mV == 0);
  }
  moving.observe(speed_spike, true, 130);
  assert(moving.info().result == mechanisms::state::error && !std::strcmp(moving.info().status, "ARM SENSOR"));
  assert(moving.info().fault_left_deg_s == 800 && !std::strcmp(moving.info().sensor_fault, "L SPEED RANGE"));
  auto invalid_right = Frame();
  invalid_right.arm_valid = false;
  invalid_right.right_deg = std::numeric_limits<double>::quiet_NaN();
  moving.observe(invalid_right, true, 140);
  assert(!moving.LiftTo(0, 4000) && !std::strcmp(moving.info().sensor_fault, "R POSITION"));

  // 复现目标 120°、停稳在 126.8°/127° 的实车读数。任一侧偏低或超过 128° 仍须等待。
  for (double right : {119.8, 127., 128., 128.2}) {
    mechanisms::lift_controller lift;
    lift.observe(Frame(0, 0), true, 0);
    assert(lift.zero_here(true) && lift.LiftTo(120, 4000));
    for (int now : {100, 200, 300}) {
      lift.observe(Frame(126.8, right), true, now);
      assert(lift.info().left_mV == 0 && lift.info().right_mV == 0);
    }
    assert(lift.at_target() == (right >= 120 && right <= 128));
  }

  // 调度器把路线中显式指定的预算原样传给真实后端。
  mechanisms::lift_adapter timed;
  mechanism::scheduler schedule;
  assert(schedule.Bind(channel::arm, timed));
  timed.Observe(Frame(), true, 0);
  assert(schedule.Start(channel::arm, lift_raised, 150, 0));
  for (int now = 10; now < 150; now += 10) {
    timed.Observe(Frame(), true, now);
    assert(schedule.Update(now));
  }
  timed.Observe(Frame(), true, 150);
  assert(schedule.Update(150) && !schedule.Info().fault && !schedule.Done(channel::arm));
  assert(schedule.WaitFinished(channel::arm) && schedule.Info().arm_timeouts == 1);
  assert(timed.Info().command.motor_mV == 0);

  // 55° 带载抬升停滞超过 600 ms 后仍可到位，持续卡住则由动作超时撤压。
  for (bool blocked : {false, true}) {
    mechanisms::lift_controller loaded;
    loaded.observe(Frame(), true, 0);
    assert(loaded.zero_here(true));
    const auto plateau = Frame(133, 26.6);
    loaded.observe(plateau, true, 10);
    assert(loaded.LiftTo(55, 4000));
    for (int now = 20; now <= 710; now += 10) {
      loaded.observe(plateau, true, now);
      assert(loaded.busy());
      assert(loaded.info().left_mV == 12000 && loaded.info().right_mV == 12000);
    }
    const auto destination = blocked ? plateau : Frame(137, 32);
    const int deadline = blocked ? 4010 : 920;
    for (int now = 720; now <= deadline; now += 10) {
      loaded.observe(destination, true, now);
      if (now < deadline)
        assert(loaded.busy());
    }
    assert(loaded.info().left_mV == 0 && loaded.info().right_mV == 0);
    if (blocked)
      assert(loaded.info().result == mechanisms::state::error && !std::strcmp(loaded.info().status, "TIMEOUT"));
    else
      assert(loaded.at_target());
  }

  // 放料时一侧仍在下降不能提前松爪。两侧位置稳定后，速度读数抖动也不应拖到超时。
  mechanisms::lift_controller placement;
  placement.observe(Frame(0, 0), true, 0);
  assert(placement.zero_here(true));
  placement.observe(Frame(45, 45), true, 10);
  assert(placement.LiftTo(25, 2000, true));
  for (int now = 20; now <= 540; now += 10) {
    auto cup = Frame(32, 32.4 + std::max(0, 400 - now) * .02);
    cup.left_deg_s = cup.right_deg_s = now % 20 ? 15 : -15;
    placement.observe(cup, true, now);
    if (now <= 400)
      assert(placement.busy());
  }
  assert(placement.at_target() && !std::strcmp(placement.info().status, "CONTACT"));
  assert(!placement.info().left_mV && !placement.info().right_mV);

  // 普通下降停滞也继续到动作截止，保持原下降电压上限。
  mechanisms::lift_controller blocked_down;
  blocked_down.observe(Frame(), true, 0);
  assert(blocked_down.zero_here(true));
  const auto raised = Frame(120, 15);
  blocked_down.observe(raised, true, 10);
  assert(blocked_down.LiftTo(10, 1000));
  for (int now = 20; now < 1010; now += 10) {
    blocked_down.observe(raised, true, now);
    assert(blocked_down.busy() && blocked_down.info().left_mV == -2500);
  }
  blocked_down.observe(raised, true, 1010);
  assert(!std::strcmp(blocked_down.info().status, "TIMEOUT") && blocked_down.info().left_mV == 0);

  // 回零时位置稳定即可完成，即使 V5 速度读数跳动。真实位移须重新计时。
  mechanisms::lift_controller return_to_zero;
  return_to_zero.observe(Frame(), true, 0);
  assert(return_to_zero.zero_here(true));
  return_to_zero.observe(raised, true, 10);
  assert(return_to_zero.LiftTo(0, 4000));
  for (int now = 20; now <= 310; now += 10) {
    auto near_zero = Frame(now < 110 ? 81.5 : 83.0, now % 20 ? -24.8 : -25.4);
    near_zero.right_deg_s = now % 20 ? 16 : -16;
    return_to_zero.observe(near_zero, true, now);
    assert(return_to_zero.info().left_mV == 0);
    if (now < 310)
      assert(return_to_zero.busy());
  }
  assert(return_to_zero.at_target());

  // 到目标附近仍用定电压，已经到目标但速度过高时切入保持，等停稳才完成。
  mechanisms::lift_controller assisted;
  assisted.observe(Frame(), true, 0);
  assert(assisted.zero_here(true) && assisted.LiftTo(65, 4000));
  assisted.observe(Frame(117.8, 12.8), true, 100);
  assert(assisted.info().left_mV == 12000 && assisted.info().right_mV == 12000);
  auto rising = Frame(142, 37);
  rising.left_deg_s = rising.right_deg_s = 100;
  assisted.observe(rising, true, 200);
  assert(assisted.info().left_mV == 12000 && assisted.info().reference_deg_s == 0);
  rising.left_deg += 3;
  rising.right_deg += 3;
  assisted.observe(rising, true, 210);
  assert(assisted.info().left_mV == 0 && assisted.busy());
  for (int now : {300, 400, 500}) {
    auto settled = Frame(147, 42);
    settled.left_deg_s = settled.right_deg_s = now == 300 ? 20 : 0;
    assisted.observe(settled, true, now);
    assert(assisted.busy() && assisted.info().left_mV == 0);
  }
  assisted.observe(Frame(147, 42), true, 600);
  assert(assisted.at_target() && assisted.info().left_mV == 0);
  assert(assisted.LiftTo(10, 4000));
  assert(assisted.info().left_mV == -2500 && assisted.info().right_mV == -2500);
  auto falling = Frame(95, -10);
  falling.left_deg_s = falling.right_deg_s = -90;
  assisted.observe(falling, true, 650);
  assert(assisted.info().reference_deg_s < 0 && assisted.info().reference_deg_s > -15);
  assert(assisted.info().left_mV > -2500);
  falling.left_deg -= 4;
  falling.right_deg -= 4;
  assisted.observe(falling, true, 660);
  assert(assisted.info().reference_deg_s == 0 && assisted.info().left_mV == 0 && assisted.busy());
  auto placed = Frame(90, -15);
  placed.right_deg_s = 16;  // 已进入保持后，位置稳定即可确认放料高度。
  for (int now : {700, 770}) {
    assisted.observe(placed, true, now);
    assert(assisted.busy());
  }
  assisted.observe(placed, true, 780);
  assert(assisted.at_target() && assisted.info().left_mV == 0);

  // 双侧均达到目标才算有效；低侧回落时保留 hold，回弹结束后再补抬。
  mechanisms::lift_controller displaced;
  displaced.observe(Frame(), true, 0);
  assert(displaced.zero_here(true) && displaced.LiftTo(50, 4000));
  displaced.observe(Frame(131.6, 24.4), true, 100);
  assert(displaced.busy() && displaced.info().left_mV == 12000);
  displaced.observe(Frame(132, 27), true, 200);
  assert(displaced.busy() && displaced.info().left_mV == 0);
  auto rebound = Frame(130.8, 24.4);
  rebound.right_deg_s = -25;
  for (int now : {220, 300, 400, 440}) {
    displaced.observe(rebound, true, now);
    assert(displaced.busy() && displaced.info().left_mV == 0);
  }
  rebound.right_deg_s = 0;
  displaced.observe(rebound, true, 450);
  assert(displaced.busy() && displaced.info().left_mV == 12000);
  for (int now : {460, 560, 660})
    displaced.observe(Frame(132, 27), true, now);
  assert(displaced.at_target());

  // 高侧已到允许上边界时撤压，低侧不足时保持，最终仍按超时失败。
  mechanisms::lift_controller one_side;
  one_side.observe(Frame(), true, 0);
  assert(one_side.zero_here(true) && one_side.LiftTo(58, 500));
  for (int now = 100; now < 500; now += 100) {
    one_side.observe(Frame(143, 32), true, now);
    assert(one_side.busy() && one_side.info().left_mV == 0);
  }
  one_side.observe(Frame(143, 32), true, 500);
  assert(one_side.info().result == mechanisms::state::error);
  assert(!std::strcmp(one_side.info().status, "TIMEOUT"));

  mechanisms::lift_adapter stale;
  stale.Observe(Frame(), true, 0);
  assert(!stale.Start(lift_raised, 3000, 10));
  assert(stale.Info().command.motor_mV == 0);
  stale.Observe(Frame(), true, 110);
  assert(!stale.LiftInfo().homed);

  mechanisms::lift_adapter limits;
  limits.Observe(Frame(), true, 0);
  assert(!limits.Start(55, 3000, 0));
  assert(limits.Info().command.motor_mV == 0);
  assert(!limits.Start(lift_raised, -1, 0));
  assert(!limits.Start(lift_raised, std::numeric_limits<double>::quiet_NaN(), 0));
  assert(limits.Start(lift_raised, 3000, 0));
  limits.Observe(Frame(683, 578), true, 10);
  limits.Update(10);
  assert(limits.Info().state == motion_state::error);
  assert(std::strcmp(limits.Info().reason, "POSITION LIMIT") == 0);

  for (int direction : {-1, 1}) {
    mechanisms::claw_adapter claw(direction);
    claw.Observe(true, true, 0);
    assert(claw.Start(mechanisms::preset::claw_close, 1000, 0));
    assert(claw.Info().command.motor_mV == direction * 6000);
    for (int now = 10; now <= 200; now += 10) {
      claw.Observe(true, true, now);
      claw.Update(now);
    }
    assert(claw.Info().state == motion_state::done);
    assert(claw.Info().command.motor_mV == 0);
    claw.Cancel();
    assert(claw.Start(mechanisms::preset::claw_open, 1000, 200));
    assert(claw.Info().command.motor_mV == -direction * 6000);
    claw.Observe(true, false, 210);
    assert(claw.Info().command.motor_mV == 0);
    assert(claw.Info().state == motion_state::cancelled);
    claw.Observe(true, true, 220);
    assert(!claw.Start(55, 1000, 220));
    assert(!claw.Start(mechanisms::preset::claw_close, 1000, 230));
  }
  mechanisms::claw_adapter claw_timeout(1);
  claw_timeout.Observe(true, true, 0);
  assert(claw_timeout.Start(mechanisms::preset::claw_open, 100, 0));
  claw_timeout.Observe(true, true, 100);
  claw_timeout.Update(100);
  assert(claw_timeout.Info().state == motion_state::error);
  assert(claw_timeout.Info().command.motor_mV == 0);
  mechanisms::claw_adapter claw_offline(1);
  claw_offline.Observe(false, true, 0);
  assert(!claw_offline.Start(mechanisms::preset::claw_close, 1000, 0));

  // 与Wait/调度器一致：恰好在截止时完成可成功，迟到或尚未完成均撤压报超时。
  for (bool late : {false, true}) {
    mechanisms::claw_controller boundary;
    boundary.observe(true, true, 0);
    assert(boundary.ClawClose(200, 200));
    boundary.observe(true, true, 100);
    boundary.observe(true, true, 150);
    boundary.observe(true, true, late ? 210 : 200);
    assert(boundary.info().result == (late ? mechanisms::state::error : mechanisms::state::done));
    assert(boundary.info().millivolts == 0);
    mechanisms::lift_controller lift_boundary;
    lift_boundary.observe(Frame(), true, 0);
    assert(lift_boundary.zero_here(true));
    assert(lift_boundary.LiftTo(240, 300));
    for (int now : {100, 150, 200, 250})
      lift_boundary.observe(Frame(320, 215), true, now);
    lift_boundary.observe(Frame(320, 215), true, late ? 310 : 300);
    assert(lift_boundary.info().result == (late ? mechanisms::state::error : mechanisms::state::done));
    assert(lift_boundary.info().left_mV == 0 && lift_boundary.info().right_mV == 0);
  }

  // 原毫米入口保留：没有三点实测标定就拒绝驱动，不猜高度换算。
  mechanisms::lift_controller uncalibrated;
  uncalibrated.observe(Frame(), true, 0);
  assert(uncalibrated.zero_here(true));
  assert(!uncalibrated.LiftHeightTo(200, 3000));
  assert(std::strcmp(uncalibrated.info().status, "HEIGHT NOT CAL") == 0);
}
