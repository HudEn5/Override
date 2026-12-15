#include "autonomous.h"

namespace {
// 关闭后恢复原来的 212° / -110°。两个瞄准点是同一蓝座在各段里程计中的估计值，待实测。
constexpr bool AIM_AT_GOAL = true;
}

// A 键和场控共用蓝方 rolling 路线，保留实车采集的 STEP 编号。
void autonomous_program::RunRoutine() {
  using namespace route;
  using mechanism::channel;
  auto first_approach = DriveStraight(250, 350, 4000);
  first_approach.push_handoff_mm = 20;
  first_approach.push_entry_limit_rpm = 100;
  auto goal_approach = DriveStraight(405, 300, 4000);
  goal_approach.push_handoff_mm = 25;
  auto midfield = DriveTurnDriveToHeadingWithLift(-270, -78, 1400, 150, 600, 0, 2000, 14000);
  midfield.stop_at_goal = true;
  midfield.goal_sprint_ms = 1800;  // 仅在最后冲中场时启用。

  static const std::initializer_list<command> rolling = {
      // 放预装：夹紧，前推与抬臂同周期启动；两者完成就下降，降到放料高度再松爪。
      ClawClose(750, 12, 4.0, 4000),  // 闭合 750 ms 后以 4 V 持续夹紧，直到开爪。
      LiftTo(45, 3000),
      PushFor(700, 4.0, 4000),
      WaitMechanism(channel::arm, 4000),
      LiftTo(10, 3000),
      WaitMechanism(channel::arm, 4000),
      ClawOpen(300, 12, 500),

      // 降到零位，沿原方向倒离蓝座，转到车尾正对墙，再贴墙并直行翻 Toggle。
      HoldArmDown(4000),  // 与倒车并行回零，贴墙时由下压动作接管。
      DriveStraight(-300, 350, 3000),
      TurnToHeading(-45, 250, 3000),
      Wait(0, 1000),  // 保留 STEP 编号，转完直接贴墙，不等手臂回零。
      // 贴墙开始以最高 1.5 V 向下预紧，离墙前进 200 mm 或累计 2300 ms 后恢复 hold。
      // 蓝方对照测试只记录建议值，改为 wall_mode::apply 可恢复贴墙校正。
      AtRearWall(PushForToggle(600, -3.5, 1.5, 200, 2300, 3000), -42.0, -99.0, wall_mode::record_only),

      // 贴墙后以两个移动弯绕开蓝座，再慢进 25 mm 夹取第一组。
      DriveTurnDriveToPose(120, -35, 755.924, -351.743, -5, 150, 300, 350, 13000),
      DriveStraight(25, 20, 2500),
      ClawClose(300, 12, 4.0, 1500),
      WaitMechanism(channel::claw, 1500),
      LiftTo(50, 4000),
      TurnToHeading(115, 250, 3000),
      WaitMechanism(channel::arm, 4500),
      first_approach,

      // 到蓝座预备位后对准限位，推靠后降到放料高度再松爪。
      PushFor(380, 4.0, 2400),
      LiftTo(10, 4000),
      WaitMechanism(channel::arm, 4000),
      ClawOpen(300, 12, 1000),

      // 第二组：倒退、右转、前进连续执行。两个占位在同一周期跳过。
      DriveTurnDriveToHeading(-300, 75, 640, 150, 400, 10000),
      Wait(0, 1000),
      Wait(0, 1000),
      DriveStraight(60, 45, 8000),
      WaitMechanism(channel::claw, 4000),
      ClawClose(300, 12, 4.0, 1500),

      // 原地转向蓝座，同时抬臂。等待结束后前推。
      LiftTo(100, 3000),
      AIM_AT_GOAL ? TurnToGoal(542, 146, 212, 250, 3000) : TurnToHeading(212, 250, 3000),
      WaitMechanism(channel::arm, 3000),
      PushFor(580, 4.0, 3500),

      // 推靠蓝座后降到放料高度，再松爪。
      LiftTo(25, 2000),
      WaitMechanism(channel::arm, 2500),
      WaitMechanism(channel::claw, 1500),
      ClawOpen(300, 12, 1000),

      // 退离蓝座，调整到取料高度，再驶向导入筒。
      DriveStraight(-250, 350, 4000),
      LiftTo(5, 2000),
      Wait(0, 1000),
      TurnToHeading(90, 250, 3000),
      DriveTurnDriveToHeading(530, 55, 6, 150, 300, 9000),
      Wait(0, 1000),
      PushFor(480, 3.0, 5050),
      ClawClose(300, 12, 4.0, 1500),

      // 从导入筒倒出，转向蓝座并抬臂，最后推靠放料。
      DriveStraight(-400, 180, 4000),
      // 在 405 mm 进座直行之前对准，保持直行与 Push 的连续交接。
      AIM_AT_GOAL ? TurnToGoal(564, 64, -110, 250, 3000) : TurnToHeading(-110, 250, 3000),
      LiftTo(120, 4000),
      goal_approach,
      PushFor(300, 4.0, 3000),
      WaitMechanism(channel::arm, 4000),
      LiftTo(25, 3000),
      WaitMechanism(channel::arm, 3500),
      WaitMechanism(channel::claw, 1500),
      ClawOpen(300, 12, 1000),

      // 后退 270 mm 给车头留出避开蓝座的空间，转向 -78° 时同步降臂，出弯后冲向中场。
      midfield,
      Wait(0, 1000),  // 占位：转向已并入上一项。
      Wait(0, 1000),  // 占位：降臂已并入 WithLift。
      Wait(0, 1000),  // 占位：保持末尾 STEP 编号。
  };
  RunRoute(rolling, pace::sprint);
}
