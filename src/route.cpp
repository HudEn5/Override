#include "autonomous.h"

void autonomous_program::RunRoutine() {
  using namespace route;
  using mechanism::channel;
  static const std::initializer_list<command> path = {
      // 放预装：夹紧，前推与抬臂同周期启动；两者完成就下降，降到放料高度再松爪。
      ClawClose(750, 12, 4.0, 4000),  // 闭合 2 秒后以 4 V 持续夹紧，直到开爪。
      LiftTo(45, 4000),
      PushFor(700, 4.0, 4000),
      WaitMechanism(channel::arm, 4000),
      LiftTo(15, 4000),
      WaitMechanism(channel::arm, 4000),
      //**WaitMechanism(channel::claw, 4000),
      ClawOpen(300, 12, 1000),
      //**WaitMechanism(channel::claw, 1000),
      //2.11s

      // 降到零位，沿原方向倒离蓝座，转到车尾正对墙，再贴墙并直行翻 Toggle。
      LiftTo(0, 4000),
      //**WaitMechanism(channel::arm, 4000),
      DriveStraight(-300, 350, 3000),
      TurnToHeading(-45, 250, 3000),
      PushFor(550, -3.5, 2500),
      DriveStraight(120, 350, 2500),

      // 翻完 Toggle 后按上轮实测航向和行程绕过蓝座。
      TurnToHeading(-35, 250, 3000),
      DriveStraight(565.3, 350, 6000),
      // 从上轮绕行落点 (466.7, -352.6) 去当前目标 (750, -286)。
      TurnToHeading(-5, 250, 3000),
      DriveStraight(270, 350, 4000),
      // DriveTurnDrive(565.3, 30, 270, turn_mode::rolling, 150, 350, 13000),
      DriveStraight(45, 20, 2500),
      ClawClose(300, 12, 4.0, 1500),
      WaitMechanism(channel::claw, 1500),
      //9.59s

      // // 在抓取位原地转向蓝座预备位，同时抬臂。转向和抬臂都完成后再前进。
      LiftTo(50, 4000),
      TurnToHeading(115, 250, 3000),
      WaitMechanism(channel::arm, 4500),
      DriveStraight(250, 350, 4000),

      // // 到蓝座预备位后对准限位，推靠后降到放料高度再松爪。
      PushFor(380, 4.0, 2500),
      LiftTo(10, 4000),
      WaitMechanism(channel::arm, 4000),
      ClawOpen(300, 12, 1000),
      DriveStraight(-300, 350, 4000),
      //14.2s

      // 取下一件得分物并夹紧。
      TurnToHeading(77, 250, 3000),
      DriveStraight(600, 300, 8000),
      DriveStraight(80, 45, 8000),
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
      DriveStraight(-300, 350, 4000),
      //21.08s-21.90

      // 退离蓝座，调整到取料高度，再驶向导入筒。
      LiftTo(0, 2000),
      //**WaitMechanism(channel::arm, 2500),
      PushFor(100, 4.0, 1000),
      TurnToHeading(90, 250, 3000),
      DriveStraight(525, 300, 4000),
      TurnToHeading(55, 250, 3000),
      //**DriveStraight(100, 100, 4000),
      PushFor(400, 3.0, 5000),
      ClawClose(300, 12, 4.0, 1500),


      // 从导入筒倒出，转向蓝座并抬臂，最后推靠放料。
      DriveStraight(-400, 180, 4000),
      TurnToHeading(-110,250, 3000),
      LiftTo(120, 4000),
      DriveStraight(280, 300, 4000),
      PushFor(500, 4.0, 3000),
      WaitMechanism(channel::arm, 4000),
      LiftTo(25, 3000),
      WaitMechanism(channel::arm, 3500),
      WaitMechanism(channel::claw, 1500),
      ClawOpen(300, 12, 1000),

      //
      DriveStraight(-200, 400, 4000),
      TurnToHeading(-60,250, 3000),
      LiftTo(0, 2000),
      //**PushFor(800, 4.0, 8000),
      DriveStraight(1400, 600,8000),

  };
  RunRoute(path, pace::sprint);
}
