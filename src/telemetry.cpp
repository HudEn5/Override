#include "control-config.h"
#include "runtime-info.h"
#include "drive-sampling.h"
#include "robot-config.h"
#include <cstdio>

namespace {
void PrintVelocity(unsigned int sequence, const drive::velocity_loop_info& v) {
  printf("DVL,%u,%.1f,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%d\n", sequence, v.time_ms, v.left_target_rpm,
         v.right_target_rpm, v.left_error_rpm, v.right_error_rpm, v.left_correction_mV, v.right_correction_mV,
         v.active);
}
void PrintHeading(unsigned int sequence, const drive::heading_info& h) {
  printf("DHD,%u,%.1f,%.2f,%.2f,%.2f,%.1f,%d,%d,%d\n", sequence, h.time_ms, h.angle_deg, h.target_deg,
         h.error_deg, h.correction_mV, h.locked, h.ready, h.active);
}
// 独立协议：余量是当前直线段，附带进度、入弯实测速度和横向偏差；不复用DCR整程余量。
void PrintRolling(unsigned int sequence, const drive::rolling_info& r) {
  printf("DRL,%u,%.1f,%.1f,%d,%d,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%d,%u,%u,%.1f,%.2f\n", sequence,
         r.time_ms, r.elapsed_ms, r.phase, static_cast<int>(r.state), r.distance_mm, r.segment_remaining_mm,
         r.angle_deg, r.reference_deg, r.error_deg, r.rate_deg_s, r.center_rpm, r.left_target_rpm,
         r.right_target_rpm, r.left_mV, r.right_mV, r.completed_turns, r.total_turns, r.measured_entry_mm_s, r.lateral_mm);
  PrintVelocity(sequence, r.velocity);
}
void PrintMotion(unsigned int sequence, const test_info& test) {
  if (!test.visible)
    return;
  if (test.selected == test_motion::straight) {
    const auto& m = test.straight.motion;
    printf("DTP,%u,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%d,%d\n", sequence, m.time_ms, m.elapsed_ms,
           m.reference_mm, m.reference_rpm, m.distance_mm, m.target_rpm, m.remaining_mm, m.duration_ms,
           m.running, m.phase);
    PrintHeading(sequence, test.straight.heading);
    PrintVelocity(sequence, test.straight.velocity);
  } else if (test.selected == test_motion::turn) {
    const auto& t = test.turn;
    printf("DTN,%u,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%d,%d\n", sequence, t.time_ms, t.elapsed_ms,
           t.angle_deg, t.target_deg, t.error_deg, t.rate_deg_s, t.target_rpm, t.left_mV, t.right_mV,
           static_cast<int>(t.state));
    if (t.profiled)
      printf("DTA,%u,%.1f,%.1f,%.2f,%.2f,%.1f,%.2f,%d,%.2f\n", sequence, t.time_ms, t.elapsed_ms,
             t.reference_deg, t.reference_rate_deg_s, t.profile_duration_ms, t.profile_peak_deg_s,
             t.profile_phase, t.reference_deg - t.angle_deg);
    PrintVelocity(sequence, t.velocity);
  } else {
    const auto& c = test.corner;
    printf("DCR,%u,%.1f,%.1f,%d,%d,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%d\n", sequence, c.time_ms,
           c.elapsed_ms, c.phase, static_cast<int>(c.state), c.distance_mm, c.remaining_mm, c.angle_deg,
           c.reference_deg, c.error_deg, c.rate_deg_s, c.center_rpm, c.left_target_rpm, c.right_target_rpm,
           c.left_mV, c.right_mV);
    PrintVelocity(sequence, c.velocity);
  }
}
}

// 唯一串口打印线程。锁内只复制状态，所有格式化和外设访问都在锁外完成。
void DriveTelemetry() {
  unsigned teach_batch = 0, teach_index = 0;
  unsigned reported_route = 0, diagnostic_run = 0, reported_arm_timeouts = 0;
  unsigned reported_arm_pulse = 0, handoff_run = 0, handoff_step = 0;
  unsigned placement_step = 0, approach_step = ~0u;
  unsigned wall_step = ~0u, push_heading_step = ~0u;
  unsigned reported_warnings = 0;
  double rolling_end_ms = -1;
  vex::timer teach_poll;
  while (true) {
    if (teach_poll.time(vex::msec) >= 100) {
      teach_poll.reset();
      // 每次最多发一条短记录，时间戳取自主循环，离墙和闭爪单独留帧。
      pickup_sample p;
      if (PopPickupSample(p)) {
        printf("DPK,%u,%u,%u,%.0f,%u,%.1f,%.1f,%.2f,%d,%u,%.1f,%.1f,%.1f,%.1f,%.0f,%d\n",
               p.sequence, p.run, p.step, p.time_ms, p.event, p.pose.x_mm, p.pose.y_mm, p.pose.heading_deg,
               p.pose.valid && !p.pose.needs_reset, p.samples, p.left, p.right, p.peak_left, p.peak_right,
               p.peak_ms, p.min_arm_mV);
        fflush(stdout);
      }
      const auto point = ReadTeachPacket();
      if (point.index && (teach_batch != point.batch || teach_index != point.index)) {
        printf("DWP,%u,%u,%u,%.1f,%.1f,%.1f\n", point.batch, point.index, point.total,
               point.point.x_mm, point.point.y_mm, point.point.heading_deg);
        fflush(stdout);
        teach_batch = point.batch;
        teach_index = point.index;
      }
      const auto info = ReadRuntimeInfo();
      const auto& arm = info.arm_tuning;
      if (info.telemetry && arm.visible && arm.run && arm.run != reported_arm_pulse) {
        // 时间、试次、脉冲耗时、指令电压、左右电机角度与角速度、状态。
        printf("DAT,%.1f,%u,%.1f,%d,%.2f,%.2f,%.2f,%.2f,%s\n", arm.time_ms, arm.run,
               arm.elapsed_ms, info.output.arm_mV, info.lift.left_deg, info.lift.right_deg,
               arm.left_deg_s, arm.right_deg_s, arm.status);
        if (info.output.arm_mV == 0)
          reported_arm_pulse = arm.run;
        fflush(stdout);
      }
    }
    drive::sample value;
    unsigned int dropped = 0;
    if (drive::PopSample(value, dropped)) {
#if !BARTMOSS_HIGH_SPEED
      drive::PrintSample(value, dropped);
#endif
      const runtime_info info = ReadRuntimeInfo();
      printf("DPO,%u,%.1f,%.2f,%.2f,%.2f,%d,%d\n", value.sequence, info.pose.time_ms, info.pose.x_mm,
             info.pose.y_mm, info.pose.heading_deg, info.pose.valid, info.pose.needs_reset);
      PrintMotion(value.sequence, info.test);
      const bool route_terminal =
          info.local_selection && info.local_mode != runtime::local_mode::test && info.automatic.run;
      if (info.route_debug || info.autonomous_period || route_terminal) {
        const auto& a = info.automatic;
        printf("DRA,%u,%.1f,%u,%u,%d,%d,%d,%d,%d\n", value.sequence, a.time_ms, a.run, a.step,
               static_cast<int>(a.motion), a.active, a.finished, a.waiting, static_cast<int>(a.result));
        if (a.run != diagnostic_run) {
          diagnostic_run = a.run;
          reported_arm_timeouts = 0;
          placement_step = 0;
          rolling_end_ms = -1;
          approach_step = ~0u;
          wall_step = ~0u;
          push_heading_step = ~0u;
          reported_warnings = 0;
        }
        if (info.local_selection && a.warning_count > reported_warnings) {
          // 序号跳变表示快照之间告警超过缓存容量；完整数量保留在主控。
          if (a.warning_count - reported_warnings > autonomous_info::warning_capacity)
            reported_warnings = a.warning_count - autonomous_info::warning_capacity;
          while (reported_warnings < a.warning_count) {
            const auto& w = a.warnings[reported_warnings % autonomous_info::warning_capacity];
            ++reported_warnings;
            printf("DWR,%u,%u,%u,%.0f,%s\n", a.run, reported_warnings, w.step, w.time_ms, w.reason);
          }
        }
        const auto& push_heading = a.push_heading;
        if (info.local_selection && push_heading.finished && push_heading.step != push_heading_step) {
          printf("DPA,%u,%u,%.2f,%.2f\n", a.run, push_heading.step,
                 push_heading.before_deg, push_heading.after_deg);
          push_heading_step = push_heading.step;
        }
        const auto& wall = a.wall;
        if (info.local_selection && wall.result && wall.step != wall_step) {
          printf("DWC,%u,%u,%.0f,%s,%.1f,%.1f,%.2f,%.1f,%.1f,%.2f\n", a.run, wall.step,
                 wall.before.time_ms, wall.result, wall.before.x_mm, wall.before.y_mm,
                 wall.before.heading_deg, wall.candidate.x_mm, wall.candidate.y_mm, wall.candidate.heading_deg);
          wall_step = wall.step;
        }
        if (a.mechanisms.arm_timeouts > reported_arm_timeouts) {
          reported_arm_timeouts = a.mechanisms.arm_timeouts;
          printf("DMT,%u,%.1f,%u,%u\n", value.sequence, a.time_ms, a.run, reported_arm_timeouts);
        }
        const auto& h = a.handoff;
        if (h.push_step && (a.run != handoff_run || h.push_step != handoff_step)) {
          printf("DPH,%u,%u,%u,%.1f,%.2f,%.2f,%.2f,%d\n", value.sequence, a.run, h.push_step, h.time_ms,
                 h.remaining_mm, h.left_rpm, h.right_rpm, h.stopped);
          handoff_run = a.run;
          handoff_step = h.push_step;
        }
        const bool new_terminal = a.finished && a.run != reported_route;
        const auto& lift = info.lift;
        // 只在本地 LOG 开启时按动作汇总，短于回传间隔的状态也能读到。
        const auto& placement = a.placement;
        if (info.local_selection && placement.result && placement.wait_step != placement_step &&
            (placement.open_delay_ms >= 0 || new_terminal)) {
          // 后两列是降臂完成时的实际角度、到下发开爪指令的间隔（-1 表示未下发）。
          printf("DPL,%u,%u,%u,%.1f,%.1f,%s,%.2f,%.1f\n", value.sequence, a.run, placement.wait_step,
                 placement.target_deg, placement.elapsed_ms, placement.result, placement.actual_deg,
                 placement.open_delay_ms);
          placement_step = placement.wait_step;
        }
        const auto& approach = a.approach;
        if (info.local_selection && approach.finished && approach.step != approach_step) {
          printf("DLS,%u,%u,%u,%.1f,%u,%d,%d,%.2f,%.2f\n", value.sequence, a.run, approach.step,
                 approach.elapsed_ms, approach.starts, approach.min_mV, approach.max_mV,
                 approach.peak_rpm, approach.peak_heading_deg);
          approach_step = approach.step;
        }
        const auto& roll = a.rolling;
        if (info.local_selection && roll.completed_turns && roll.time_ms != rolling_end_ms &&
            (roll.state == drive::rolling_state::done || roll.state == drive::rolling_state::error)) {
          printf("DRX,%u,%u,%u,%.2f,%.2f,%.1f\n", value.sequence, a.run, a.rolling_step,
                 roll.exit_rate_deg_s, roll.peak_exit_error_deg, roll.last_10_mm_ms);
          if (roll.bridged_samples || roll.goal_contact)
            printf("DRG,%u,%u,%u,%u,%d,%.1f\n", value.sequence, a.run, a.rolling_step,
                   roll.bridged_samples, roll.goal_contact, roll.segment_remaining_mm);
          if (roll.deferred_positions || roll.feedforward_only_ms > 0)
            printf("DGS,%u,%u,%u,%u,%.1f\n", value.sequence, a.run, a.rolling_step,
                   roll.deferred_positions, roll.feedforward_only_ms);
          rolling_end_ms = roll.time_ms;
        }
        const auto& arm = a.mechanisms.channels[static_cast<int>(mechanism::channel::arm)];
        if (info.local_selection && a.run && arm.claimed &&
            ((a.active && (lift.result == mechanisms::state::running || arm.action.hold_zero)) || new_terminal)) {
          // 记录同一主循环快照中的左右角度、目标和实际发布的电压指令。
          printf("DAL,%u,%u,%u,%.1f,%.2f,%.2f,%.2f,%d,%s,%.1f,%.1f\n", value.sequence, a.run, a.step,
                 lift.elapsed_ms, lift.left_deg, lift.right_deg, lift.target_deg, info.output.arm_mV,
                 lift.status, lift.reference_deg_s, lift.measured_deg_s);
        }
        const auto& claw = a.mechanisms.channels[static_cast<int>(mechanism::channel::claw)];
        if (info.local_selection && claw.claimed && (a.active || new_terminal)) {
          printf("DCL,%u,%u,%u,%d,%s\n", value.sequence, a.run, a.step, info.output.claw_mV,
                 info.claw.status);
        }
        if (new_terminal) {
          // 每轮只在原始日志记一次退出原因，沿用现有 LOG 开关与 DRA 格式。
          printf("DRE,%u,%u,%u,%d,%s\n", value.sequence, a.run, a.step, static_cast<int>(a.result), a.status);
          if (info.local_selection && lift.sensor_fault && lift.result == mechanisms::state::error) {
            printf("DSA,%u,%u,%u,%s,%.1f,%.1f\n", value.sequence, a.run, a.step,
                   lift.sensor_fault, lift.fault_left_deg_s, lift.fault_right_deg_s);
          }
          const bool rolling = a.motion == autonomous_motion::rolling;
          const auto& fault = rolling ? a.rolling.speed_fault : a.drive.speed_fault;
          if ((rolling || a.motion == autonomous_motion::straight) && fault.reason) {
            const auto& q = fault.quality;
            // 故障时实际被控制器读取的样本；原始日志每轮最多一条。
            printf("DSF,%u,%u,%u,%s,%u,%.1f,%u,%u,%u,%u\n", value.sequence, a.run, a.step, fault.reason,
                   fault.sequence, q.dt_ms, q.left.position_pair_mask, q.right.position_pair_mask,
                   q.left.jump_mask, q.right.jump_mask);
            // 同一故障采样序号，依次为 LF、LM、LBD、LBU、RF、RM、RBD、RBU。
            const auto& l = q.left.raw_rpm;
            const auto& r = q.right.raw_rpm;
            printf("DSE,%u,%u,%u,%u,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f\n",
                   value.sequence, a.run, a.step, fault.sequence, l[0], l[1], l[2], l[3], r[0], r[1], r[2], r[3]);
          }
          reported_route = a.run;
        }
        test_info motion;
        const bool moving_route = (info.route_debug || info.autonomous_period) && a.run;
        if (moving_route && a.motion == autonomous_motion::push) {
          const auto& p = a.push;
          printf("DPS,%u,%.1f,%.1f,%.1f,%d,%d,%d,%d,%.2f,%.2f\n", value.sequence, p.time_ms, p.elapsed_ms,
                 p.duration_ms, p.left_mV, p.right_mV, static_cast<int>(p.state), p.settling, p.left_rpm,
                 p.right_rpm);
        }
        if (moving_route && a.motion == autonomous_motion::rolling)
          PrintRolling(value.sequence, a.rolling);
        motion.visible = moving_route && a.motion != autonomous_motion::none &&
                         a.motion != autonomous_motion::push && a.motion != autonomous_motion::rolling;
        motion.selected = a.motion == autonomous_motion::corner ? test_motion::corner
                          : a.motion == autonomous_motion::turn ? test_motion::turn
                                                                : test_motion::straight;
        motion.straight = a.drive;
        motion.turn = a.turn;
        motion.corner = a.corner;
        PrintMotion(value.sequence, motion);
      }
#if BARTMOSS_HIGH_SPEED
      const auto& h = info.tuning;
      if (info.test.visible && h.run)
        printf("DHS,%u,%.1f,%u,%u,%d,%d,%.1f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%d\n", value.sequence,
               h.time_ms, h.run, h.stage + 1, h.direction, static_cast<int>(h.state), h.elapsed_ms,
               info.test.straight.motion.distance_mm, info.test.straight.motion.remaining_mm, h.peak_rpm,
               h.peak_heading_deg, h.speed_rms_rpm, h.high_voltage_ms, h.at_speed_ms, h.qualified);
#endif
#if BARTMOSS_CALIBRATION
      if (info.calibration.visible && info.calibration.feedforward)
        PrintHeading(value.sequence, info.calibration.heading);
      if (info.calibration.visible && info.calibration.speed_control)
        PrintVelocity(value.sequence, info.calibration.velocity);
#endif
      if (config::ARM_SERIAL_LOG) {
        printf("BMV,%u,%d,%d,%d,%d,%.2f,%.2f,%d,%d,%.2f,%.2f\n", info.tick, info.input.arm_up,
               info.input.arm_down, info.output.arm_enabled, info.output.arm_mV,
               ArmL ? ArmL->position(vex::deg) * config::ARM_UP_DIRECTION : 0.0,
               ArmR ? ArmR->position(vex::deg) * config::ARM_UP_DIRECTION : 0.0, ArmL && ArmL->installed(),
               ArmR && ArmR->installed(), ArmL ? ArmL->current(vex::amp) : 0.0,
               ArmR ? ArmR->current(vex::amp) : 0.0);
      }
      fflush(stdout);
    }
    vex::wait(10, vex::msec);
  }
}
