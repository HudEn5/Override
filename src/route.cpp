#include "autonomous.h"

namespace {
// ↓ 从同一起点测整线，各阶段累加；A 和场控固定使用 original。
enum class blue_stage { original, baseline, retreat, goal_handoff, goal_heading, pickup_turn, first_goal_push, reverse_pickup, bin_approach };
constexpr blue_stage BLUE_TEST_STAGE = blue_stage::reverse_pickup;

template <blue_stage Stage, typename... Commands>
std::initializer_list<route::command> BluePath(const Commands&... detour) {
  using namespace route;
  using mechanism::channel;
  constexpr bool test = Stage != blue_stage::original;
  constexpr bool short_retreat = test && Stage != blue_stage::baseline;
  constexpr bool tilt_goal = Stage == blue_stage::goal_heading || Stage == blue_stage::pickup_turn;
  constexpr bool roll_pickup = Stage == blue_stage::pickup_turn;
  auto goal_approach = DriveStraight(test ? 405 : 420, 300, 4000);
  constexpr bool bin_approach = Stage == blue_stage::bin_approach;
  constexpr bool reverse_pickup = Stage == blue_stage::reverse_pickup || bin_approach;
  constexpr bool first_goal_push = Stage == blue_stage::first_goal_push || reverse_pickup;
  if (Stage == blue_stage::goal_handoff || tilt_goal || first_goal_push)
    // ↓ 实测贴近蓝座时可停在目标前 12～23 mm；仍须规划结束并停稳才推靠。
    goal_approach.push_handoff_mm = Stage == blue_stage::reverse_pickup ? 25 : 12;
  auto first_approach = DriveStraight(250, 350, 4000);
  // 只在最后冲向中场的 1400 mm 直线上允许顶到 Goal 后直接结束路线。
  auto midfield = DriveTurnDriveToHeadingWithLift(-230, -78, 1400, 150, 600, 0, 2000, 14000);
  midfield.stop_at_goal = true;
  midfield.goal_sprint_ms = 1800;  // 只从出弯开始计时。设为 0 恢复原来的精确停车。
  if (first_goal_push) {
    first_approach.push_handoff_mm = 20;
    first_approach.push_entry_limit_rpm = 100;
  }
  static const std::initializer_list<command> path = {
      // 放预装：夹紧，前推与抬臂同周期启动；两者完成就下降，降到放料高度再松爪。
      ClawClose(750, 12, 4.0, 4000),  // 闭合 2 秒后以 4 V 持续夹紧，直到开爪。
      LiftTo(45, 3000),
      PushFor(700, 4.0, 4000),
      WaitMechanism(channel::arm, 4000),
      LiftTo(10, 3000),
      WaitMechanism(channel::arm, 4000),
      //**WaitMechanism(channel::claw, 4000),
      ClawOpen(300, 12, 500),
      //**WaitMechanism(channel::claw, 1000),
      //2.11s

      // 降到零位，沿原方向倒离蓝座，转到车尾正对墙，再贴墙并直行翻 Toggle。
      HoldArmDown(4000),  // 与倒车并行回零，贴墙时由下压动作接管。
      DriveStraight(-300, 350, 3000),
      TurnToHeading(-45, 250, 3000),
      Wait(0, 1000),  // 保留 STEP 编号，转完直接贴墙，不等手臂回零。
      //* 原 550ms；末段多走 6mm，按约 35ms 补足，确保车尾仍能压到墙。
      // 贴墙开始以最高 1.5 V 向下预紧，离墙前进 200 mm 或累计 2300 ms 后恢复 hold。
      PushForToggle(600, -3.5, 1.5, 200, 2300, 3000),
      // ↓ 高速段沿 -5° 多走 20 mm，慢进等量缩短。A 和场控保留原距离。
      detour...,
      DriveStraight(test ? 25 : 45, 20, 2500),
      ClawClose(300, 12, 4.0, 1500),
      WaitMechanism(channel::claw, 1500),
      LiftTo(50, 4000),
      TurnToHeading(115, 250, 3000),
      WaitMechanism(channel::arm, 4500),
      first_approach,

      // // 到蓝座预备位后对准限位，推靠后降到放料高度再松爪。
      PushFor(380, 4.0, 2400),
      LiftTo(10, 4000),
      WaitMechanism(channel::arm, 4000),
      ClawOpen(300, 12, 1000),
      // ↓ 退足 300 mm 再开始右转，出弯后 640 mm 快进 + 60 mm 慢进。
      reverse_pickup ? DriveTurnDriveToHeading(-300, 75, 640, 150, 400, 10000) : DriveStraight(-300, 350, 4000),
      //14.2s

      // 取下一件得分物并夹紧。
      reverse_pickup ? Wait(0, 1000) : roll_pickup ? DriveTurnDriveToPose(893, 265, 77, 100, 400, 10000) : TurnToHeading(77, 250, 3000),
      // 合并动作后用零时长占位，主循环当周期跳过，保留历轮采集的 STEP 编号。
      (reverse_pickup || roll_pickup) ? Wait(0, 1000) : DriveStraight(600, 300, 8000),
      DriveStraight(reverse_pickup ? 60 : 100, 45, 8000),
      WaitMechanism(channel::claw, 4000),
      ClawClose(300, 12, 4.0, 1500),


      // 原地转向蓝座，同时抬臂。等待结束后前推。
      LiftTo(100, 3000),
      TurnToHeading(212, 250, 3000),
      WaitMechanism(channel::arm, 3000),
      PushFor(480, 4.0, 3500),
      //**PushFor(100, 4.0, 1000),

      // 推靠蓝座后降到放料高度，再松爪。
      LiftTo(25, 2000),
      WaitMechanism(channel::arm, 2500),
      WaitMechanism(channel::claw, 1500),
      ClawOpen(300, 12, 1000),
      // STEP 37：退离蓝座后，在转向 90° 的当拍降臂到 0°，接着前进到桶前。
      bin_approach ? DriveTurnDriveToHeadingWithLift(-250, 90, 525, 150, 350, 0, 2000, 10000)
                   : DriveStraight(short_retreat ? -250 : -300, 350, 4000),
      //21.08s-21.90

      // 退离蓝座，调整到取料高度，再驶向导入筒。
      bin_approach ? Wait(0, 1000) : LiftTo(5, 2000),
      //**WaitMechanism(channel::arm, 2500),
      short_retreat ? Wait(0, 1000) : PushFor(100, 4.0, 1000),
      bin_approach ? Wait(0, 1000) : TurnToHeading(90, 250, 3000),
      //**bin_approach ? Wait(0, 1000) : DriveStraight(530, 300, 4000),
      //**TurnToHeading(55, 250, 3000),
      //* 直行 530 后不停车转 55°，接着推导入桶。after 6mm 是 rolling 允许的最短末段。
      bin_approach ? Wait(0, 1000) : DriveTurnDriveToHeading(530, 55, 6, 150, 300, 9000),
      Wait(0, 1000),  //* 占位：转向已并入上一项。
      //**DriveStraight(100, 100, 4000),
      //**DriveTurnDrive(525, -35, 100, turn_mode::rolling, 150, 300, 11000),  // 需先启用上一行 DriveStraight(100)；-35=从90转到55
      //**DriveCorner(525, -35, 100, 300, 11000),  // 同上，圆弧过渡不停车
      PushFor(480, 3.0, 5050),
      ClawClose(300, 12, 4.0, 1500),


      // 从导入筒倒出，转向蓝座并抬臂，最后推靠放料。
      DriveStraight(-400, 180, 4000),
      TurnToHeading(tilt_goal ? -111 : -110, 250, 3000),
      LiftTo(120, 4000),
      goal_approach,
      //**DriveTurnDrive(0, -165, 420, turn_mode::rolling, 150, 300, 10000),  // 替代上面“TurnToHeading(-110)+DriveStraight(420)”（-165=从55转到-110）；LiftTo(120) 需保留在它上方
      //**DriveCorner(0, -165, 420, 300, 10000),  // 同上，圆弧过渡不停车
      PushFor(300, 4.0, 3000),
      WaitMechanism(channel::arm, 4000),
      LiftTo(25, 3000),
      WaitMechanism(channel::arm, 3500),
      WaitMechanism(channel::claw, 1500),
      ClawOpen(300, 12, 1000),
      //30.12s

      //
      //**DriveStraight(-200, 400, 4000),
      //**TurnToHeading(-60,250, 3000),
      //**LiftTo(0, 2000),
      // 退足 230 mm 给车头留出避开蓝座的空间，转向 -78° 时同步降臂，出弯后冲向中场。
      midfield,
      Wait(0, 1000),  //* 占位：转向已并入上一项。
      Wait(0, 1000),  //* 占位：降臂已并入 WithLift。
      Wait(0, 1000),  //* 占位：保持末尾 STEP 编号。
      //**PushFor(800, 4.0, 8000),
      //**DriveTurnDrive(0, 50, 1400, turn_mode::rolling, 150, 600, 12000),  // 替代上面“TurnToHeading(-60)+DriveStraight(1400)”（+50=从-110转到-60）；本版 LiftTo(0) 已并入 WithLift，若要恢复需把 LiftTo(0) 放回它上方
      //**DriveCorner(0, 50, 1400, 600, 12000),  // 同上，圆弧过渡不停车

  };
  return path;
}
}  // 命名空间

void autonomous_program::RunRoutine() {
  using namespace route;
  static const auto original = BluePath<blue_stage::original>(DriveStraight(120, 350, 2500), TurnToHeading(-38, 250, 3000),
                                        DriveStraight(565.3, 350, 6000), TurnToHeading(-5, 250, 3000),
                                        DriveStraight(270, 350, 4000));
  static const auto rolling = BluePath<BLUE_TEST_STAGE>(DriveTurnDriveToPose(120, -35, 755.924, -351.743, -5, 150, 300, 350, 13000));
  RunRoute(test_rolling_in_route ? rolling : original, pace::sprint);
}
