#include "robot-config.h"
#include "control-config.h"
#include <cmath>

vex::brain Brain;
vex::controller Controller(vex::primary);
vex::competition Competition;

vex::motor* LF = nullptr;
vex::motor* LM = nullptr;
vex::motor* LBD = nullptr;
vex::motor* LBU = nullptr;
vex::motor* RF = nullptr;
vex::motor* RM = nullptr;
vex::motor* RBD = nullptr;
vex::motor* RBU = nullptr;
vex::motor* ArmL = nullptr;
vex::motor* ArmR = nullptr;
vex::motor* Claw = nullptr;
vex::digital_out* TogglePiston = nullptr;
vex::digital_out* AuxPiston = nullptr;

namespace {
// 统一遍历具名设备；通过指针地址表写回各设备变量。
vex::motor** const LeftDrive[4] = {&LF, &LM, &LBD, &LBU};
vex::motor** const RightDrive[4] = {&RF, &RM, &RBD, &RBU};
bool arm_moving = false;
bool claw_moving = false;
vex::brakeType last_arm_stop = config::ARM_BRAKE_MODE;
vex::brakeType last_claw_stop = config::CLAW_BRAKE_MODE;
vex::inertial* Inertial = nullptr;
vex::timer InertialTimer;
bool inertial_calibration_started = false;

bool RegisterPort(int port, bool required, bool (&used)[22]) {
  if (port == 0 && !required)
    return true;
  if (port < 1 || port > 21) {
    Brain.Screen.print("Assign smart ports 1-21");
    return false;
  }
  if (used[port]) {
    Brain.Screen.print("Duplicate smart port: %d", port);
    return false;
  }
  used[port] = true;
  return true;
}

vex::motor* CreateMotor(const config::Motor& setting, vex::brakeType brake) {
  if (setting.port == 0)
    return nullptr;
  // SDK 端口索引从 0 开始；配置文件使用主控上标注的端口编号。
  vex::motor* motor = new vex::motor(setting.port - 1, setting.gear, setting.reversed);
  motor->setStopping(brake);
  motor->stop();
  return motor;
}

vex::triport::port& ThreeWirePort(char port) {
  switch (port) {
    case 'A':
      return Brain.ThreeWirePort.A;
    case 'B':
      return Brain.ThreeWirePort.B;
    case 'C':
      return Brain.ThreeWirePort.C;
    case 'D':
      return Brain.ThreeWirePort.D;
    case 'E':
      return Brain.ThreeWirePort.E;
    case 'F':
      return Brain.ThreeWirePort.F;
    case 'G':
      return Brain.ThreeWirePort.G;
    default:
      return Brain.ThreeWirePort.H;  // 仅在端口校验通过后调用。
  }
}

int ReadAxis(int axis) {
  switch (axis) {
    case 1:
      return Controller.Axis1.position();
    case 2:
      return Controller.Axis2.position();
    case 3:
      return Controller.Axis3.position();
    case 4:
      return Controller.Axis4.position();
    default:
      return 0;
  }
}

bool Pressed(config::Button button) {
  switch (button) {
    case config::Button::R1:
      return Controller.ButtonR1.pressing();
    case config::Button::R2:
      return Controller.ButtonR2.pressing();
    case config::Button::L1:
      return Controller.ButtonL1.pressing();
    case config::Button::L2:
      return Controller.ButtonL2.pressing();
    case config::Button::A:
      return Controller.ButtonA.pressing();
    case config::Button::B:
      return Controller.ButtonB.pressing();
    case config::Button::X:
      return Controller.ButtonX.pressing();
    case config::Button::Y:
      return Controller.ButtonY.pressing();
    case config::Button::Up:
      return Controller.ButtonUp.pressing();
    case config::Button::Down:
      return Controller.ButtonDown.pressing();
    case config::Button::Left:
      return Controller.ButtonLeft.pressing();
    case config::Button::Right:
      return Controller.ButtonRight.pressing();
  }
  return false;
}

void SetVoltage(vex::motor* motor, int millivolts) {
  if (!motor)
    return;
  if (millivolts == 0)
    motor->stop();
  else
    motor->spin(vex::fwd, millivolts, vex::voltageUnits::mV);
}
vex::brakeType StopMode(manual::stopping mode, vex::brakeType configured) {
  switch (mode) {
    case manual::stopping::coast:
      return vex::coast;
    case manual::stopping::brake:
      return vex::brake;
    case manual::stopping::hold:
      return vex::hold;
    default:
      return configured;
  }
}
}  // 匿名命名空间

namespace hardware {
bool Initialize() {
  // 先检查全部配置，再创建设备或写入输出。
  bool used[22] = {};
  Brain.Screen.setCursor(2, 1);
  for (int i = 0; i < 4; ++i) {
    if (!RegisterPort(config::LEFT_DRIVE[i].port, true, used) ||
        !RegisterPort(config::RIGHT_DRIVE[i].port, true, used))
      return false;
  }
  for (int i = 0; i < 3; ++i) {
    if (!RegisterPort(config::STRUCTURE_MOTORS[i].port, true, used))
      return false;
  }
  if (!RegisterPort(config::INERTIAL_PORT, false, used))
    return false;

  if (config::TogglePiston < 'A' || config::TogglePiston > 'H' ||
      config::AuxPiston < 'A' || config::AuxPiston > 'H' || config::AuxPiston == config::TogglePiston) {
    Brain.Screen.print("Invalid three-wire port");
    return false;
  }

  for (int i = 0; i < 4; ++i) {
    *LeftDrive[i] = CreateMotor(config::LEFT_DRIVE[i], config::BRAKE_MODE);
    *RightDrive[i] = CreateMotor(config::RIGHT_DRIVE[i], config::BRAKE_MODE);
  }
  ArmL = CreateMotor(config::ArmL, config::ARM_BRAKE_MODE);
  ArmR = CreateMotor(config::ArmR, config::ARM_BRAKE_MODE);
  // 保留原显示归零；自动抬升还会记录首帧偏移，启动前须把手臂放在机械起点。
  if (ArmL) {
    ArmL->setPosition(0, vex::deg);
  }
  if (ArmR) {
    ArmR->setPosition(0, vex::deg);
  }
  Claw = CreateMotor(config::Claw, config::CLAW_BRAKE_MODE);
  TogglePiston = new vex::digital_out(ThreeWirePort(config::TogglePiston));
  TogglePiston->set(config::PISTON_INITIAL_STATE);
  AuxPiston = new vex::digital_out(ThreeWirePort(config::AuxPiston));
  AuxPiston->set(config::PISTON_INITIAL_STATE);
  if (config::INERTIAL_PORT != 0) {
    Inertial = new vex::inertial(config::INERTIAL_PORT - 1, vex::turnType::left);
    if (Inertial->installed()) {
      Inertial->calibrate();
      InertialTimer.reset();
      inertial_calibration_started = true;
    }
  }
  return true;
}

mechanisms::feedback ReadMechanismFeedback() {
  mechanisms::feedback result;
  result.arm_online = ArmL && ArmR && ArmL->installed() && ArmR->installed();
  result.claw_online = Claw && Claw->installed();
  if (result.arm_online) {
    // 正值统一为抬升方向；两侧安装差异已由电机 reversed 处理。
    result.left_deg = ArmL->position(vex::deg) * config::ARM_UP_DIRECTION;
    result.right_deg = ArmR->position(vex::deg) * config::ARM_UP_DIRECTION;
    result.left_deg_s = ArmL->velocity(vex::rpm) * 6.0 * config::ARM_UP_DIRECTION;
    result.right_deg_s = ArmR->velocity(vex::rpm) * 6.0 * config::ARM_UP_DIRECTION;
    result.arm_valid = std::isfinite(result.left_deg) && std::isfinite(result.right_deg) &&
                       std::isfinite(result.left_deg_s) && std::isfinite(result.right_deg_s);
  }
  return result;
}

manual::input ReadInput() {
  manual::input input;
  input.y_axis = ReadAxis(config::YAxis);
  input.angular_axis = ReadAxis(config::AngularAxis);
  input.arm_ready = ArmL && ArmR && ArmL->installed() && ArmR->installed();
  input.arm_up = Pressed(config::ArmUp);
  input.arm_down = Pressed(config::ArmDown);
  input.claw_close = Pressed(config::ClawClose);
  input.claw_open = Pressed(config::ClawOpen);
  input.toggle = Pressed(config::Toggle);
  input.test_start = Pressed(config::TestStart);
  input.aux_toggle = config::AuxToggle == config::TestStart ? input.test_start : Pressed(config::AuxToggle);
  input.test_cancel = Pressed(config::TestCancel);
  input.telemetry = Pressed(config::Telemetry);
  input.test_next = Pressed(config::TestNext);
  input.test_previous = Pressed(config::TestPrevious);
  input.test_positive = Pressed(config::TestPositive);
  input.test_negative = Pressed(config::TestNegative);
  return input;
}

void Apply(const manual::output& output, bool write_drive, bool brake_drive, bool coast_drive) {
  if (write_drive) {
    for (int i = 0; i < 4; ++i) {
      // 测试停车直接刹车，避免先按普通手控停止方式再发一次刹车。
      if ((brake_drive || coast_drive) && output.left_mV == 0) {
        if (*LeftDrive[i])
          (*LeftDrive[i])->stop(brake_drive ? vex::brake : vex::coast);
      } else
        SetVoltage(*LeftDrive[i], output.left_mV);
      if ((brake_drive || coast_drive) && output.right_mV == 0) {
        if (*RightDrive[i])
          (*RightDrive[i])->stop(brake_drive ? vex::brake : vex::coast);
      } else
        SetVoltage(*RightDrive[i], output.right_mV);
    }
  }
  const bool arm_ready = ArmL && ArmR && ArmL->installed() && ArmR->installed();
  const int voltage = output.arm_enabled && arm_ready ? output.arm_mV : 0;
  const auto arm_stop = StopMode(output.arm_stop, config::ARM_BRAKE_MODE);
  if (voltage != 0) {
    // 两台电机同周期接收电压，左右安装方向由各自的反转配置处理。
    ArmL->spin(vex::fwd, voltage * config::ARM_UP_DIRECTION, vex::voltageUnits::mV);
    ArmR->spin(vex::fwd, voltage * config::ARM_UP_DIRECTION, vex::voltageUnits::mV);
    arm_moving = true;
  } else if (arm_moving || (output.arm_stop != manual::stopping::configured && arm_stop != last_arm_stop)) {
    // 仅在停止的瞬间记录内置 hold 位置，避免循环改写保持点。
    if (ArmL)
      ArmL->stop(arm_stop);
    if (ArmR)
      ArmR->stop(arm_stop);
    arm_moving = false;
    last_arm_stop = arm_stop;
  }
  const auto claw_stop = StopMode(output.claw_stop, config::CLAW_BRAKE_MODE);
  if (output.claw_mV != 0) {
    SetVoltage(Claw, output.claw_mV);
    claw_moving = true;
  } else if (claw_moving ||
             (output.claw_stop != manual::stopping::configured && claw_stop != last_claw_stop)) {
    if (Claw)
      Claw->stop(claw_stop);
    claw_moving = false;
    last_claw_stop = claw_stop;
  }
  if (TogglePiston)
    TogglePiston->set(output.toggle_piston);
  if (AuxPiston)
    AuxPiston->set(output.aux_piston);
}
void GetDriveMotorCount(int& left_count, int& right_count) {
  left_count = 0;
  right_count = 0;
  for (int i = 0; i < 4; ++i) {
    if (*LeftDrive[i] && (*LeftDrive[i])->installed())
      ++left_count;
    if (*RightDrive[i] && (*RightDrive[i])->installed())
      ++right_count;
  }
}

drive::feedback ReadDriveFeedback() {
  drive::feedback result;
  for (int i = 0; i < 4; ++i) {
    vex::motor* motors[2] = {*LeftDrive[i], *RightDrive[i]};
    drive::motor_feedback* values[2] = {&result.left[i], &result.right[i]};
    for (int side = 0; side < 2; ++side) {
      if (motors[side] && motors[side]->installed()) {
        values[side]->online = true;
        values[side]->rpm = motors[side]->velocity(vex::rpm);
        values[side]->millivolts = motors[side]->voltage(vex::voltageUnits::mV);
        // 八台均读取位置，供 TP 速度差分和 SDK 异常转速替代使用。
        values[side]->position_deg = motors[side]->position(vex::deg);
        values[side]->position_valid = std::isfinite(values[side]->position_deg);
        if (side == 0 && i < 2) {
          // 保留 LM 与同侧 LF 的独立位置、电流读数，便于和 SDK 转速交叉比较。
          values[side]->current_A = motors[side]->current(vex::amp);
          values[side]->diagnostic_valid =
              values[side]->position_valid && std::isfinite(values[side]->current_A);
        }
      }
    }
  }
  return result;
}

bool ReadDrivePosition(double& left_deg, double& right_deg) {
  double left_sum = 0.0;
  double right_sum = 0.0;
  for (int i = 0; i < 4; ++i) {
    vex::motor* left = *LeftDrive[i];
    vex::motor* right = *RightDrive[i];
    if (!left || !right || !left->installed() || !right->installed())
      return false;
    left_sum += left->position(vex::deg);
    right_sum += right->position(vex::deg);
  }
  if (!std::isfinite(left_sum) || !std::isfinite(right_sum))
    return false;
  left_deg = left_sum / 4.0;
  right_deg = right_sum / 4.0;
  return true;
}

InertialState ReadInertial(double& rotation) {
  if (!Inertial || !Inertial->installed()) {
    inertial_calibration_started = false;
    return InertialState::offline;
  }
  // 掉线或启动时未识别到传感器，需要重启程序完成静止校准。
  if (!inertial_calibration_started)
    return InertialState::fault;
  const double elapsed = InertialTimer.time(vex::msec);
  if (Inertial->isCalibrating())
    return elapsed < 8000 ? InertialState::calibrating : InertialState::fault;
  if (elapsed < 500)
    return InertialState::calibrating;
  rotation = Inertial->rotation(vex::deg);
  return std::isfinite(rotation) ? InertialState::ready : InertialState::fault;
}
}  // 硬件接口命名空间
