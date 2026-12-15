#include "autonomous.h"
#include <cstring>

namespace {
// 放料顺序：降臂、等手臂、（可选）等夹爪、开爪。回零、调姿等独立动作不启用接触完成。
bool IsPlacementSequence(const route::command* lift, const route::command* end) {
  auto next = lift + 1;
  if (next == end || next->kind != route::action::mechanism_wait ||
      next->mechanism_channel != mechanism::channel::arm)
    return false;
  ++next;
  if (next != end && next->kind == route::action::mechanism_wait &&
      next->mechanism_channel == mechanism::channel::claw)
    ++next;
  return next != end && next->kind == route::action::mechanism_start &&
         next->mechanism_channel == mechanism::channel::claw &&
         next->mechanism_request.kind == mechanism::operation::claw_open;
}
}  // 命名空间

// 每拍统计取件慢进的启停、沿行驶方向的平均电压和速度峰值。
void approach_info::Observe(unsigned current_step, double distance_mm, const drive::straight_info& drive,
                            const drive::velocity_feedback& speed, bool done) {
  if (step != current_step) {
    *this = approach_info();
    step = current_step;
  }
  const int voltage = (drive.left_mV + drive.right_mV) / 2 * (distance_mm < 0 ? -1 : 1);
  if (voltage && !powered)
    ++starts;
  powered = voltage != 0;
  min_mV = std::min(min_mV, voltage);
  max_mV = std::max(max_mV, voltage);
  peak_rpm = std::max(peak_rpm, std::fabs((speed.left_rpm + speed.right_rpm) / 2));
  peak_heading_deg = std::max(peak_heading_deg, std::fabs(drive.heading.error_deg));
  elapsed_ms = drive.motion.elapsed_ms;
  finished = done;
}

void autonomous_program::Update(bool permitted, const drive::straight_feedback& feedback, double now) {
  wall_corrected = false;
  // 停车已经撤掉所有输出。持续使能时保留首次终态，直到下一次重新使能。
  if (permitted && previously_permitted && info.finished)
    return;
  if (permitted && (!std::isfinite(now) || now < 0 || (previously_permitted && now < route_time))) {
    if (continue_route) {
      // 时钟失效时无法判断动作期限。立即撤输出，保留路线进度，等待有效时钟。
      if (info.active && !clock_paused) {
        clock_paused = true;
        if (Busy())
          FailStep("CLOCK ERR");
        else
          Warn(info.step, "CLOCK ERR");
        CancelAll();
        info.status = "CLOCK WAIT";
        Publish();
      }
      return;
    }
    previously_permitted = true;
    FinishRoutine("CLOCK ERR");
    Publish();
    return;
  }
  clock_paused = false;
  frame = feedback;
  frame.heading_deg += heading_offset_deg;
  route_time = now;
  info.time_ms = std::isfinite(now) ? now : info.time_ms;
  Chassis.Observe(frame, permitted, now);
  Turning.Observe(frame, permitted, now);
  Cornering.Observe(frame, permitted, now);
  Rolling.Observe(frame, permitted, now);
  Pushing.Observe(frame, permitted, now);
  if (!permitted) {
    if (info.active)
      FinishRoutine("DISABLED", route_result::cancelled);
    info.active = false;
    previously_permitted = false;
    Publish();
    return;
  }
  if (!previously_permitted) {
    route_pace = route::pace::normal;
    Mechanisms.Reset(now, continue_route);
    info.warning_count = 0;
    trigger_pending = false;
    Chassis.Reset();
    Turning.Reset();
    Cornering.Reset();
    Rolling.Reset();
    info.motion = autonomous_motion::none;
    Pushing.Reset();
    info.active = true;
    info.finished = false;
    info.step = 0;
    ++info.run;
    info.handoff = push_handoff_info();
    info.push_heading = push_heading_info();
    info.wall = wall_info();
    info.placement = placement_info();
    info.approach = approach_info();
    info.rolling_step = 0;
    info.elapsed_ms = route_started_at = -1;
    point_stage = point_phase::idle;
    retrying_start = false;
    route_step_started = false;
    rolling_span = 1;
    rolling_to_pose = false;
    info.waiting = false;
    info.result = route_result::running;
    waiting_ready = true;
    info.status = "RUN";
  }
  previously_permitted = true;
  if (info.active && preload_distance_deg > 0) {
    const auto& arm = Mechanisms.Info().channels[static_cast<unsigned>(mechanism::channel::arm)];
    const double center_deg = (frame.position.left_deg + frame.position.right_deg) * .5;
    if (arm.action.kind != mechanism::operation::toggle_preload || arm.feedback.state != drive::motion_state::running)
      preload_distance_deg = 0;
    else if (!frame.position.valid || !std::isfinite(center_deg)) {
      Mechanisms.ReleasePreload();
      preload_distance_deg = 0;
    } else if (info.motion == autonomous_motion::push) {
      // 贴墙和制动期间持续更新起点。直行、原地转和移动转向共用左右轮平均行程。
      wall_position_deg = center_deg;
    } else if (center_deg - wall_position_deg >= preload_distance_deg) {
      Mechanisms.ReleasePreload();
      preload_distance_deg = 0;
    }
  }
  if (info.active && !Mechanisms.Update(now)) {
    if (!continue_route) {
      FinishRoutine(Mechanisms.Info().fault);
      return;
    }
    // 这里只剩调度器自身的时钟或状态异常。单通道故障已在调度器内部隔离。
    Warn(info.step, Mechanisms.Info().fault);
    Mechanisms.Reset(now, true);
    preload_distance_deg = 0;
  }
  if (continue_route && info.active) {
    for (unsigned i = 0; i < 3; ++i) {
      const auto& current = Mechanisms.Info().channels[i];
      const auto& previous = info.mechanisms.channels[i];
      if ((current.failed && !previous.failed) || (current.timed_out && !previous.timed_out))
        Warn(mechanism_step[i], current.feedback.reason);
    }
  }
  if (info.active && waiting_ready) {
    if (!feedback.motors_online || !feedback.inertial_ready || !feedback.velocity.valid ||
        !feedback.position.valid || !feedback.stopped) {
      info.status = "WAIT READY";
      Publish();
      return;
    }
    waiting_ready = false;
    route_started_at = now;
  }
  if ((point_stage != point_phase::idle || rolling_to_pose) && !PointPoseReady()) {
    FailStep("POSE ERROR");
    Publish();
    return;
  }
  if (!OwnershipValid()) {
    FailStep("CONTROL OWNER");
    return;
  }
  switch (info.motion) {
    case autonomous_motion::straight:
      Chassis.UpdateDriveStraight();
      break;
    case autonomous_motion::turn:
      Turning.UpdateTurn();
      break;
    case autonomous_motion::corner:
      Cornering.UpdateCorner();
      break;
    case autonomous_motion::rolling:
      info.rolling_step = info.step;
      Rolling.Update();
      if (Rolling.Info().goal_contact && !continue_route) {
        FinishRoutine("GOAL STOP", route_result::done);
        return;
      }
      break;
    case autonomous_motion::push:
      Pushing.Update();
      break;
    case autonomous_motion::none:
      break;
  }
  if (ActiveState() == drive::motion_state::error || ActiveState() == drive::motion_state::cancelled) {
    FailStep(ActiveStatus(), ActiveState() == drive::motion_state::cancelled ? route_result::cancelled
                                                                           : route_result::error);
    return;
  }
  if (info.active && !FireMechanismTrigger())
    return;
  if (info.active)
    RunRoutine();
  if (!OwnershipValid())
    FailStep("CONTROL OWNER");
  Publish();
}

// 每周期只推进当前动作；Wait 使用主循环时钟，不调用阻塞等待或创建额外任务。
void autonomous_program::RunRoute(std::initializer_list<route::command> commands, route::pace pace) {
  route_pace = pace;
  if (commands.size() == 0) {
    FinishRoutine("EMPTY", route_result::done);
    return;
  }
  // 仅从本周期刚结束的直行传给紧随其后的推靠，后续周期不继承入速许可。
  double push_entry_rpm = 0;
  while (info.active && info.step < commands.size()) {
    const auto& command = *(commands.begin() + info.step);
    if (!route_step_started) {
      rolling_span = 1;
      const unsigned starting_step = info.step;
      if (!std::isfinite(command.timeout_ms) || command.timeout_ms <= 0) {
        FailStep("TIMEOUT CONFIG");
        return;
      }
      if (!retrying_start)
        action_started_at = route_time;
      const double start_delay = route_time - action_started_at;
      if (start_delay >= command.timeout_ms || start_delay > START_MOVING_RETRY_MS) {
        FailStep(start_delay >= command.timeout_ms ? "TIMEOUT" : "MOVING");
        return;
      }
      bool started = false;
      switch (command.kind) {
        case route::action::mechanism_start: {
          auto request = command.mechanism_request;
          if (request.kind == mechanism::operation::lift_angle)
            request.finish_on_contact = IsPlacementSequence(&command, commands.end());
          if (request.kind == mechanism::operation::preset)
            request.preset = command.preset;
          if (!StartScheduled(command.mechanism_channel, request, command.timeout_ms))
            return;
          if (request.kind == mechanism::operation::claw_open && info.placement.result &&
              info.placement.open_delay_ms < 0)
            info.placement.open_delay_ms = route_time - info.placement.finished_ms;
          ++info.step;
          continue;
        }
        case route::action::mechanism_wait:
          if (!Mechanisms.Claimed(command.mechanism_channel)) {
            FailStep("MECH NOT STARTED");
            return;
          }
          info.motion = autonomous_motion::none;
          info.waiting = true;
          started = true;
          break;
        case route::action::straight_trigger:
          if (!std::isfinite(command.trigger_mm) || command.trigger_mm < 0 ||
              !std::isfinite(command.distance_mm) || command.trigger_mm > std::fabs(command.distance_mm) ||
              command.preset < 0 || !std::isfinite(command.mechanism_timeout_ms) ||
              command.mechanism_timeout_ms <= 0 || (!continue_route && !Mechanisms.Available(command.mechanism_channel))) {
            FailStep("MECH TRIGGER CONFIG");
            return;
          }
          trigger_command = command;
          trigger_command.mechanism_request.preset = command.preset;
          trigger_pending = true;
          started = StartDriveStraight(command.distance_mm, command.maximum_rpm);
          if (started && !FireMechanismTrigger())
            return;
          break;
        case route::action::drive_turn_drive:
          if (!std::isfinite(command.before_mm) || command.before_mm < 0 ||
              !std::isfinite(command.after_mm) || command.after_mm < 0 || !std::isfinite(command.angle_deg) ||
              std::fabs(command.angle_deg) > 180) {
            FailStep("ROUTE CONFIG");
            return;
          }
          transfer_phase = 0;
          if (command.transition == route::turn_mode::stop) {
            started = StartDriveStraight(command.before_mm, command.maximum_rpm);
          } else if (command.transition == route::turn_mode::rolling) {
            drive::rolling_leg legs[drive::MAX_ROLLING_TURNS];
            rolling_span = 0;
            for (unsigned index = info.step; index < commands.size(); ++index) {
              const auto& next = *(commands.begin() + index);
              if (next.kind != route::action::drive_turn_drive ||
                  next.transition != route::turn_mode::rolling)
                break;
              if (rolling_span == drive::MAX_ROLLING_TURNS) {
                FailStep("ROLL TOO LONG");
                return;
              }
              auto& leg = legs[rolling_span++];
              leg.before_mm = next.before_mm;
              leg.angle_deg = next.angle_deg;
              leg.after_mm = next.after_mm;
              leg.maximum_rpm = next.maximum_rpm;
              leg.entry_mm_s = next.entry_speed_mm_s;
              leg.timeout_ms = next.timeout_ms;
            }
            // 连续转弯块按段独立计时，入口等待只扣第一段的预算。
            legs[0].timeout_ms -= start_delay;
            started = StartRollingPath(legs, rolling_span);
          }
          break;
        case route::action::rolling_to_heading: {
          const bool lift_at_turn = command.mechanism_request.kind == mechanism::operation::lift_angle;
          if (lift_at_turn && (!std::isfinite(command.mechanism_request.target) ||
                               !std::isfinite(command.mechanism_timeout_ms) || command.mechanism_timeout_ms <= 0 ||
                               (!continue_route && !Mechanisms.Available(mechanism::channel::arm)))) {
            FailStep("MECH TRIGGER CONFIG");
            return;
          }
          drive::rolling_leg leg;
          leg.before_mm = command.before_mm;
          leg.angle_deg = std::remainder(std::remainder(command.angle_deg, 360.) -
                                         std::remainder(frame.heading_deg, 360.), 360.);
          if (leg.angle_deg == -180.) leg.angle_deg = 180.;
          leg.after_mm = command.after_mm;
          leg.stop_at_goal = command.stop_at_goal;
          leg.goal_sprint_ms = command.goal_sprint_ms;
          leg.entry_mm_s = command.entry_speed_mm_s;
          leg.maximum_rpm = command.maximum_rpm;
          leg.timeout_ms = command.timeout_ms;
          info.motion = autonomous_motion::rolling;
          started = Rolling.StartPath(&leg, 1, true, true);
          if (started && lift_at_turn) {
            trigger_command = command;
            trigger_pending = true;
          }
          break;
        }
        case route::action::rolling_to_pose:
          started = StartRollingToPose(command);
          break;
        case route::action::straight:
          if (command.push_handoff_mm != 0 || command.push_entry_limit_rpm != 0) {
            const auto* next = commands.begin() + info.step + 1;
            if (next == commands.end() || next->kind != route::action::push ||
                !(command.distance_mm * next->volts > 0) || !(command.push_handoff_mm > 0) ||
                !(command.push_handoff_mm < std::fabs(command.distance_mm)) ||
                !(command.push_entry_limit_rpm >= 0 && command.push_entry_limit_rpm <= command.maximum_rpm)) {
              FailStep("ROUTE CONFIG");
              return;
            }
          }
          started = StartDriveStraight(command.distance_mm, command.maximum_rpm,
                                       command.push_entry_limit_rpm > 0 ? 0 : command.push_handoff_mm);
          break;
        case route::action::turn:
          started = StartTurnRelative(command.angle_deg, command.maximum_rpm);
          break;
        case route::action::heading:
          started = StartTurnToHeading(command.angle_deg, command.maximum_rpm);
          break;
        case route::action::goal_heading: {
          double target = command.angle_deg;
          const double distance = std::hypot(command.x_mm - position.x_mm, command.y_mm - position.y_mm);
          if (PointPoseReady() && std::isfinite(distance) && distance > point_settings.position_tolerance_mm) {
            const double bearing = frame.heading_deg + PointBearingError(command);
            // 两次顶座实测偏转约 6～9°。超出试调范围时不追逐异常坐标。
            const double correction = std::remainder(bearing - target, 360.);
            if (std::fabs(correction) <= 10.)
              target += correction;
          }
          started = StartTurnToHeading(target, command.maximum_rpm);
          break;
        }
        case route::action::corner:
          started =
              StartDriveCorner(command.before_mm, command.angle_deg, command.after_mm, command.maximum_rpm);
          break;
        case route::action::point:
          point_realignments = 0;
          started = StartPoint(command);
          break;
        case route::action::swing:
          info.motion = autonomous_motion::turn;
          Turning.Configure(config::SwingControl(turn_settings));
          Turning.Observe(frame, true, route_time);
          started = Turning.StartSwingRelative(command.angle_deg, command.maximum_rpm, command.fixed_side);
          break;
        case route::action::push:
          started = StartPushFor(command.duration_ms, command.volts, push_entry_rpm);
          if (started && command.volts > 0) {
            info.push_heading.step = info.step;
            info.push_heading.before_deg = frame.heading_deg;
            info.push_heading.finished = false;
          }
          if (started && command.mechanism_request.kind == mechanism::operation::toggle_preload) {
            const auto& motion = straight_settings.motion;
            const double distance_deg = command.trigger_mm * 360. * motion.motor_revs_per_wheel_rev /
                                        (3.141592653589793 * motion.wheel_diameter_mm);
            if (!(command.volts < 0) || command.duration_ms <= 0 || !std::isfinite(distance_deg) || distance_deg <= 0 ||
                !(command.mechanism_timeout_ms > 0 && command.mechanism_timeout_ms <= 3000)) {
              FailStep("TOGGLE CONFIG");
              return;
            }
            if (!StartScheduled(mechanism::channel::arm, command.mechanism_request, command.mechanism_timeout_ms))
              return;
            preload_distance_deg = distance_deg;
          }
          if (started && info.step > 0) {
            const auto& previous = commands.begin()[info.step - 1];
            if (previous.kind == route::action::straight && previous.push_handoff_mm > 0) {
              auto& h = info.handoff;
              h.push_step = info.step;
              h.time_ms = route_time;
              h.remaining_mm = Chassis.Info().motion.remaining_mm;
              h.left_rpm = frame.velocity.left_rpm;
              h.right_rpm = frame.velocity.right_rpm;
              h.stopped = frame.stopped;
            }
          }
          push_entry_rpm = 0;
          break;
        case route::action::wait:
          if (!std::isfinite(command.duration_ms) || command.duration_ms < 0) {
            FailStep("WAIT CONFIG");
            return;
          }
          info.motion = autonomous_motion::none;
          info.waiting = true;
          wait_started = route_time;
          started = true;
          break;
        default:
          FailStep("ROUTE CONFIG");
          return;
      }
      if (!started) {
        if (!info.active || info.step != starting_step)
          return;
        const char* status = ActiveStatus();
        if (status && std::strcmp(status, "MOVING") == 0 && start_delay < START_MOVING_RETRY_MS) {
          // 暂不占用底盘，也不触发随动作启动的机构。下一周期重新验证全部启动条件。
          retrying_start = true;
          trigger_pending = false;
          info.motion = autonomous_motion::none;
          info.status = "WAIT STOP";
          info.waiting = true;
          return;
        }
        FailStep(status);
        return;
      }
      retrying_start = false;
      info.waiting = command.kind == route::action::mechanism_wait || command.kind == route::action::wait;
      route_step_started = true;
    }
    bool done = false;
    const double elapsed = route_time - action_started_at;
    const bool arm_wait = command.kind == route::action::mechanism_wait &&
                          command.mechanism_channel == mechanism::channel::arm;
    if (command.kind == route::action::mechanism_wait) {
      info.status = "WAIT MECH";
      done = Mechanisms.WaitFinished(command.mechanism_channel);
      if (arm_wait && !done && elapsed >= command.timeout_ms) {
        done = Mechanisms.TimeoutArmWait();
        if (done && continue_route)
          Warn(info.step, "ARM WAIT TIMEOUT");
      }
      if (arm_wait && done) {
        const auto& arm = Mechanisms.Info().channels[static_cast<unsigned>(mechanism::channel::arm)];
        if (arm.action.finish_on_contact && !arm.failed && !arm.timed_out) {
          info.placement.wait_step = info.step;
          info.placement.target_deg = arm.action.target;
          info.placement.elapsed_ms = route_time - arm.started_ms;
          info.placement.actual_deg = arm.feedback.arm_deg;
          info.placement.finished_ms = route_time;
          info.placement.open_delay_ms = -1;
          info.placement.result = arm.feedback.reason;
        }
      }
    } else if (command.kind == route::action::wait) {
      info.status = "WAIT";
      done = route_time - wait_started >= command.duration_ms;
    } else {
      info.status = ActiveStatus();
      done = ActiveState() == drive::motion_state::done;
      if (command.kind == route::action::straight && command.push_entry_limit_rpm > 0) {
        const auto& motion = Chassis.Info().motion;
        const double remaining = command.distance_mm > 0 ? motion.remaining_mm : -motion.remaining_mm;
        if (motion.running && remaining >= 0 && remaining <= command.push_handoff_mm &&
            Pushing.EntrySpeedReady((commands.begin() + info.step + 1)->volts, command.push_entry_limit_rpm)) {
          push_entry_rpm = command.push_entry_limit_rpm;
          done = true;
        } else {
          done = done && frame.stopped;
        }
      } else if (command.kind == route::action::straight && command.push_handoff_mm > 0)
        done = done && frame.stopped;
      if (command.kind == route::action::straight && command.maximum_rpm <= config::SLOW_APPROACH_RPM)
        info.approach.Observe(info.step, command.distance_mm, Chassis.Info(), frame.velocity, done);
    }
    // 组合阶段不重置总计时；rolling块内由执行器逐命令计时。
    const bool rolling =
        command.kind == route::action::drive_turn_drive && command.transition == route::turn_mode::rolling;
    if (!rolling && !(arm_wait && done) &&
        (elapsed > command.timeout_ms || (!done && elapsed >= command.timeout_ms))) {
      if (continue_route && command.kind == route::action::mechanism_wait && !done)
        Mechanisms.StopFailed(command.mechanism_channel, "TIMEOUT");
      FailStep("TIMEOUT");
      return;
    }
    if (command.kind == route::action::drive_turn_drive && command.transition == route::turn_mode::stop &&
        done && transfer_phase < 2) {
      ++transfer_phase;
      const bool started = transfer_phase == 1 ? StartTurnRelative(command.angle_deg, command.maximum_rpm)
                                               : StartDriveStraight(command.after_mm, command.maximum_rpm);
      if (!started)
        FailStep(transfer_phase == 1 ? Turning.Info().status : Chassis.Info().status);
      return;
    }
    if (command.kind == route::action::point && done) {
      if (!PointPoseReady()) {
        FailStep("POSE ERROR");
        return;
      }
      const double distance = std::hypot(command.x_mm - position.x_mm, command.y_mm - position.y_mm);
      const double exit_tolerance = point_stage == point_phase::driving && command.point_exit_tolerance_mm > 0
                                        ? command.point_exit_tolerance_mm : point_settings.position_tolerance_mm;
      if (distance <= exit_tolerance) {
        point_stage = point_phase::idle;
      } else if (point_stage == point_phase::facing) {
        // 原地转向也可能让中心移动；启动直行前按最新位置复核目标方位。
        // 只在转向阶段重新对准，不给直行增加横向反馈或在终点绕回。
        if (point_settings.max_heading_realignments > 0 &&
            std::fabs(PointBearingError(command)) > PointTurnTolerance(distance)) {
          if (point_realignments >= point_settings.max_heading_realignments) {
            FailStep("POINT ALIGN");
            return;
          }
          ++point_realignments;
          const unsigned point_step = info.step;
          if (!StartPoint(command) && info.active && info.step == point_step)
            FailStep(Turning.Info().status);
          return;
        }
        auto settings = straight_settings;
        settings.motion.position_tolerance_mm =
            std::min(settings.motion.position_tolerance_mm, point_settings.position_tolerance_mm / 2);
        Chassis.Configure(settings);
        Chassis.Observe(frame, true, route_time);
        info.motion = autonomous_motion::straight;
        if (!Chassis.StartDriveStraight(command.reverse_point ? -distance : distance, command.maximum_rpm)) {
          FailStep(Chassis.Info().status, Chassis.Info().state == drive::straight_state::cancelled
                                                   ? route_result::cancelled
                                                   : route_result::error);
          return;
        }
        point_stage = point_phase::driving;
        return;
      } else {
        FailStep("POINT ERROR");
        return;
      }
    }
    if (!done)
      return;
    if (command.kind == route::action::push && command.volts > 0) {
      info.push_heading.after_deg = frame.heading_deg;
      info.push_heading.finished = true;
    }
    if (command.kind == route::action::push && command.rear_wall != route::wall_mode::off && command.volts < 0)
      CorrectAtRearWall(command);
    if (push_entry_rpm > 0)
      Chassis.CancelDriveStraight();  // 仅释放直行控制器；本周期最终输出由下一步推靠发布。
    if (command.kind == route::action::rolling_to_pose) {
      rolling_to_pose = false;
      if (std::fabs(std::remainder(command.angle_deg - position.heading_deg, 360.)) > Rolling.HeadingTolerance()) {
        FailStep("END HEADING");
        return;
      }
      if (std::hypot(command.x_mm - position.x_mm, command.y_mm - position.y_mm) >
          point_settings.position_tolerance_mm) {
        FailStep("END POINT");
        return;
      }
    }
    info.step += rolling_span;
    rolling_span = 1;
    route_step_started = false;
    info.waiting = false;
  }
  if (info.active) {
    // 后台动作尚未结束时，路线末端自动等待；动作原有deadline继续生效。
    if (Mechanisms.Busy()) {
      info.motion = autonomous_motion::none;
      info.waiting = true;
      info.status = "WAIT MECH";
    } else
      FinishRoutine();
  }
}

bool autonomous_program::FireMechanismTrigger() {
  if (!trigger_pending)
    return true;
  if (trigger_command.kind == route::action::rolling_to_heading) {
    // 执行器按首段轴向实测距离和入弯轮速切换，直接复用同一个入弯时刻。
    if (Rolling.Info().phase != 2)
      return true;
  } else if (std::fabs(Chassis.Info().motion.distance_mm) < trigger_command.trigger_mm &&
             Chassis.Info().state != drive::motion_state::done) {
    // 独立直行到位窗口也算抵达末端触发点。
    return true;
  }
  trigger_pending = false;
  return StartScheduled(trigger_command.mechanism_channel, trigger_command.mechanism_request,
                        trigger_command.mechanism_timeout_ms);
}

void autonomous_program::Publish() {
  info.mechanisms = Mechanisms.Info();
  info.drive = Chassis.Info();
  info.turn = Turning.Info();
  info.corner = Cornering.Info();
  info.rolling = Rolling.Info();
  info.push = Pushing.Info();
  info.left_mV = info.right_mV = 0;
  if (!info.active)
    return;
  switch (info.motion) {
    case autonomous_motion::straight:
      info.left_mV = info.drive.left_mV;
      info.right_mV = info.drive.right_mV;
      break;
    case autonomous_motion::turn:
      info.left_mV = info.turn.left_mV;
      info.right_mV = info.turn.right_mV;
      break;
    case autonomous_motion::corner:
      info.left_mV = info.corner.left_mV;
      info.right_mV = info.corner.right_mV;
      break;
    case autonomous_motion::rolling:
      info.left_mV = info.rolling.left_mV;
      info.right_mV = info.rolling.right_mV;
      break;
    case autonomous_motion::push:
      info.left_mV = info.push.left_mV;
      info.right_mV = info.push.right_mV;
      break;
    case autonomous_motion::none:
      break;
  }
}

drive::motion_state autonomous_program::ActiveState() const {
  switch (info.motion) {
    case autonomous_motion::straight:
      return Chassis.Info().state;
    case autonomous_motion::turn:
      return Turning.Info().state;
    case autonomous_motion::corner:
      return Cornering.Info().state;
    case autonomous_motion::rolling:
      return Rolling.Info().state;
    case autonomous_motion::push:
      return Pushing.Info().state;
    case autonomous_motion::none:
      return drive::motion_state::idle;
  }
  return drive::motion_state::error;
}

const char* autonomous_program::ActiveStatus() const {
  switch (info.motion) {
    case autonomous_motion::straight:
      return Chassis.Info().status;
    case autonomous_motion::turn:
      return Turning.Info().status;
    case autonomous_motion::corner:
      return Cornering.Info().status;
    case autonomous_motion::rolling:
      return Rolling.Info().status;
    case autonomous_motion::push:
      return Pushing.Info().status;
    case autonomous_motion::none:
      return "ROUTE CONFIG";
  }
  return "CONTROL OWNER";
}

bool autonomous_program::OwnershipValid() const {
  using drive::motion_state;
  return (Chassis.Info().state != motion_state::running || info.motion == autonomous_motion::straight) &&
         (Turning.Info().state != motion_state::running || info.motion == autonomous_motion::turn) &&
         (Cornering.Info().state != motion_state::running || info.motion == autonomous_motion::corner) &&
         (Rolling.Info().state != motion_state::running || info.motion == autonomous_motion::rolling) &&
         (Pushing.Info().state != motion_state::running || info.motion == autonomous_motion::push);
}

void autonomous_program::Warn(unsigned step, const char* reason) {
  auto& warning = info.warnings[info.warning_count++ % autonomous_info::warning_capacity];
  warning.step = step;
  warning.time_ms = route_time;
  warning.reason = reason ? reason : "UNKNOWN";
}

bool autonomous_program::StartScheduled(mechanism::channel channel, const mechanism::request& request,
                                        double timeout_ms) {
  if (mechanism::scheduler::Valid(channel))
    mechanism_step[static_cast<unsigned>(channel)] = info.step;
  if (Mechanisms.Start(channel, request, timeout_ms, route_time))
    return true;
  const char* fault = Mechanisms.Info().fault;
  if (!continue_route) {
    FinishRoutine(fault);
    return false;
  }
  Warn(info.step, fault);
  Mechanisms.StopFailed(channel, fault);
  return true;  // 仅结束这次机构请求，保留并行底盘动作。
}

void autonomous_program::FailStep(const char* reason, route_result result) {
  if (!continue_route) {
    FinishRoutine(reason, result);
    return;
  }
  // 多条 rolling 合并运行时仅跨过已经执行和当前失败的项，后面的弯仍要尝试。
  if (route_step_started && rolling_span > 1 && info.motion == autonomous_motion::rolling)
    info.step += std::min(Rolling.TimedLeg(), rolling_span - 1);
  Warn(info.step, reason);
  StopDrive();
  ++info.step;
  rolling_span = 1;
  retrying_start = route_step_started = rolling_to_pose = false;
  point_stage = point_phase::idle;
  info.waiting = false;
  info.motion = autonomous_motion::none;
  info.status = reason;
  Publish();
}

void autonomous_program::StopDrive() {
  trigger_pending = false;
  Chassis.CancelDriveStraight();
  Turning.CancelTurn();
  Cornering.CancelCorner();
  Rolling.Cancel();
  Pushing.Cancel();
}

void autonomous_program::CancelAll(bool completed) {
  preload_distance_deg = 0;
  Mechanisms.Cancel(completed);
  StopDrive();
}

void autonomous_program::CorrectAtRearWall(const route::command& command) {
  auto& wall = info.wall;
  wall.step = info.step;
  wall.before = wall.candidate = position;
  if (!PointPoseReady() || position.time_ms != route_time) {
    wall.result = "POSE";
    return;
  }
  if (!Pushing.RearContactLikely()) {
    wall.result = "NO_CONTACT";
    return;
  }
  // 墙只能约束法向坐标和航向。切向位置继续沿用里程计，航向保留原圈数。
  const double rad = command.wall_heading_deg * (3.14159265358979323846 / 180);
  const double nx = std::cos(rad), ny = std::sin(rad);
  const double shift = command.wall_normal_mm - (position.x_mm * nx + position.y_mm * ny);
  const double turn = std::remainder(command.wall_heading_deg - position.heading_deg, 360.);
  if (!std::isfinite(shift) || !std::isfinite(turn) || std::fabs(shift) > 25 || std::fabs(turn) > 5) {
    wall.result = "OUTLIER";
    return;
  }
  wall.candidate.x_mm += shift * nx;
  wall.candidate.y_mm += shift * ny;
  wall.candidate.heading_deg += turn;
  // 对照测试只计算建议值，下一步继续使用本拍原始位姿和航向。
  if (command.rear_wall == route::wall_mode::record_only) {
    wall.result = "LOG_ONLY";
    return;
  }
  position = wall.candidate;
  heading_offset_deg += position.heading_deg - frame.heading_deg;
  frame.heading_deg = position.heading_deg;
  // 组合动作直接使用本拍缓存；直行和原地转向启动时自行重新读取 frame。
  Cornering.Observe(frame, true, route_time);
  Rolling.Observe(frame, true, route_time);
  wall.result = "OK";
  wall_corrected = true;
}

bool autonomous_program::PointPoseReady() const {
  return position.valid && !position.needs_reset && std::isfinite(position.x_mm) &&
         std::isfinite(position.y_mm) && std::isfinite(position.heading_deg) &&
         std::isfinite(position.time_ms) && position.time_ms >= 0 && route_time >= position.time_ms &&
         route_time - position.time_ms <= point_settings.pose_stale_ms;
}
bool autonomous_program::StartRollingToPose(const route::command& c) {
  if (!PointPoseReady()) {
    FailStep("POSE ERROR");
    return false;
  }
  constexpr double rad = 3.14159265358979323846 / 180;
  const double h = position.heading_deg * rad, via = c.via_heading_deg * rad, end = c.angle_deg * rad;
  const double dx = c.x_mm - position.x_mm - c.before_mm * std::cos(h);
  const double dy = c.y_mm - position.y_mm - c.before_mm * std::sin(h);
  if (c.single_turn_to_pose) {
    drive::rolling_leg leg;
    leg.angle_deg = std::remainder(c.angle_deg - position.heading_deg, 360.);
    leg.after_mm = dx * std::cos(end) + dy * std::sin(end);
    const double lateral = dx * std::sin(end) - dy * std::cos(end);
    if (!std::isfinite(leg.after_mm) || leg.after_mm <= point_settings.position_tolerance_mm ||
        !std::isfinite(lateral)) {
      FailStep("ROLL GEOMETRY");
      return false;
    }
    leg.entry_mm_s = c.entry_speed_mm_s;
    leg.maximum_rpm = c.maximum_rpm;
    leg.timeout_ms = c.timeout_ms;
    info.motion = autonomous_motion::rolling;
    rolling_to_pose = Rolling.StartPath(&leg, 1, true, true, lateral);
    return rolling_to_pose;
  }
  // 从第一顶点到终点的向量，由中间直线和出口直线两条有向线段相加。
  const double det = std::sin(end - via);
  if (!std::isfinite(det) || std::fabs(det) < 1e-4) {
    FailStep("ROLL GEOMETRY");
    return false;
  }
  drive::rolling_leg legs[2];
  legs[0].before_mm = c.before_mm;
  legs[0].angle_deg = std::remainder(c.via_heading_deg - position.heading_deg, 360.);
  legs[0].after_mm = (dx * std::sin(end) - dy * std::cos(end)) / det;
  legs[1].angle_deg = std::remainder(c.angle_deg - c.via_heading_deg, 360.);
  legs[1].after_mm = (dy * std::cos(via) - dx * std::sin(via)) / det;
  legs[0].entry_mm_s = c.first_entry_mm_s;
  legs[1].entry_mm_s = c.entry_speed_mm_s;
  for (auto& leg : legs) {
    leg.maximum_rpm = c.maximum_rpm;
    leg.timeout_ms = c.timeout_ms;
  }
  if (!std::isfinite(legs[0].after_mm) || legs[0].after_mm < 0 ||
      !std::isfinite(legs[1].after_mm) || legs[1].after_mm <= point_settings.position_tolerance_mm) {
    FailStep("ROLL GEOMETRY");
    return false;
  }
  info.motion = autonomous_motion::rolling;
  rolling_to_pose = Rolling.StartPath(legs, 2, true, true);
  return rolling_to_pose;
}

bool autonomous_program::StartPoint(const route::command& command) {
  if (!PointPoseReady()) {
    FailStep("POSE ERROR");
    return false;
  }
  if (!std::isfinite(command.x_mm) || !std::isfinite(command.y_mm) || !std::isfinite(command.maximum_rpm) ||
      !std::isfinite(command.point_exit_tolerance_mm) || command.point_exit_tolerance_mm < 0 ||
      command.maximum_rpm <= 0 || command.maximum_rpm > 600 || !std::isfinite(command.turn_rpm) ||
      command.turn_rpm <= 0 || command.turn_rpm > 600 ||
      !std::isfinite(point_settings.position_tolerance_mm) || point_settings.position_tolerance_mm <= 0 ||
      !std::isfinite(point_settings.pose_stale_ms) || point_settings.pose_stale_ms <= 0 ||
      !std::isfinite(point_settings.turn_finish_speed_scale) || point_settings.turn_finish_speed_scale <= 0 ||
      point_settings.max_heading_realignments > 2) {
    FailStep("POINT CONFIG");
    return false;
  }
  const double dx = command.x_mm - position.x_mm, dy = command.y_mm - position.y_mm;
  const double distance = std::hypot(dx, dy);
  if (!std::isfinite(distance)) {
    FailStep("POINT CONFIG");
    return false;
  }
  const double delta = distance <= point_settings.position_tolerance_mm ? 0 : PointBearingError(command);
  point_stage = point_phase::facing;
  auto settings = turn_settings;
  settings.angle_tolerance_deg = PointTurnTolerance(distance);
  // 严格角度窗口不变；补角下限小幅上调，仍随容差缩放且不超过普通转向配置。
  settings.minimum_finish_rpm *=
      std::min(1.0, point_settings.turn_finish_speed_scale * settings.angle_tolerance_deg /
                        turn_settings.angle_tolerance_deg);
  Turning.Configure(settings);
  Turning.Observe(frame, true, route_time);
  info.motion = autonomous_motion::turn;
  return Turning.StartTurnRelative(delta, command.turn_rpm);
}

// 位姿朝向与IMU零点可能不同，只返回相对转角，保持原坐标转换约定。
double autonomous_program::PointBearingError(const route::command& command) const {
  double delta = std::fmod(
      std::atan2(command.y_mm - position.y_mm, command.x_mm - position.x_mm) * 180 / 3.14159265358979323846 +
          (command.reverse_point ? 180.0 : 0.0) -
          std::fmod(position.heading_deg, 360.0),
      360.0);
  if (delta <= -180)
    delta += 360;
  if (delta > 180)
    delta -= 360;
  return delta;
}

double autonomous_program::PointTurnTolerance(double distance_mm) const {
  // 半径一半分给横向误差、一半给沿程误差，不放宽原角度窗口。
  return distance_mm <= point_settings.position_tolerance_mm
             ? turn_settings.angle_tolerance_deg
             : std::min(turn_settings.angle_tolerance_deg,
                        std::atan2(point_settings.position_tolerance_mm / 2, distance_mm) * 180 /
                            3.14159265358979323846);
}
