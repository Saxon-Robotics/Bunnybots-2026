package frc.robot.commands;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.gripper.Gripper;
import frc.robot.subsystems.gripper.GripperConstants;
import frc.robot.subsystems.trader.Trader;
import frc.robot.util.AutoAlign;
import org.littletonrobotics.junction.Logger;

public class Autos {
  // system check
  private static final double DRIVING_SPEED = 2.5;
  private static final double WAIT_SHORT = 3.0;
  private static final double WAIT_LONG = 5.0;

  public static Command fullSystemCheck(
      Drive drive, Elevator elevator, Arm arm, Gripper gripper, Trader trader) {
    return Commands.sequence(
        Commands.runOnce(() -> Logger.recordOutput("Autos/SystemCheck/State", "Drive")),
        // forwards
        drive.runOnce(() -> drive.runVelocity(new ChassisSpeeds(DRIVING_SPEED, 0, 0), true)),
        Commands.waitSeconds(WAIT_SHORT),
        // right
        drive.runOnce(() -> drive.runVelocity(new ChassisSpeeds(0, -DRIVING_SPEED, 0), true)),
        Commands.waitSeconds(WAIT_SHORT),
        // spin clockwise
        drive.runOnce(() -> drive.runVelocity(new ChassisSpeeds(0.0, 0, -DRIVING_SPEED), true)),
        Commands.waitSeconds(WAIT_SHORT),
        drive.runOnce(drive::stop),
        superstructureCheck(elevator, arm, gripper, trader));
  }

  public static Command superstructureCheck(
      Elevator elevator, Arm arm, Gripper gripper, Trader trader) {
    return Commands.sequence(
        Commands.runOnce(() -> Logger.recordOutput("Autos/SystemCheck/State", "Gripper")),
        gripper.intake().until(gripper::isLoaded).withTimeout(WAIT_LONG),
        Commands.runOnce(() -> Logger.recordOutput("Autos/SystemCheck/State", "Elevator")),
        elevator.l1(),
        elevator.l3(),
        Commands.runOnce(() -> Logger.recordOutput("Autos/SystemCheck/State", "EndEffector")),
        Superstructure.outtake(arm, gripper).withTimeout(WAIT_SHORT),
        arm.deepTongue().withTimeout(1.5),
        Commands.runOnce(() -> Logger.recordOutput("Autos/SystemCheck/State", "ElevatorStow")),
        elevator.stow(),
        Commands.runOnce(() -> Logger.recordOutput("Autos/SystemCheck/State", "Trader")),
        trader.eject().withTimeout(WAIT_LONG),
        Commands.waitSeconds(0.3),
        trader.reverse().withTimeout(WAIT_LONG));
  }

  public static Command scorePantry(
      int level, Drive drive, Elevator elevator, Arm arm, Gripper gripper) {
    return Commands.runOnce(() -> AutoAlign.setTarget(AutoAlign.Target.PANTRY, drive.getPose()))
        .andThen(DriveCommands.alignToTarget(drive, AutoAlign::getLastAPTarget))
        .andThen(
            switch (level) {
              case 0 -> elevator.l1();
              case 1 -> elevator.l2();
              case 2 -> elevator.l3();
              default -> Commands.none();
            })
        .andThen(Superstructure.outtake(arm, gripper).withTimeout(GripperConstants.OUTTAKE_TIMEOUT))
        .andThen(elevator.stow());
  }
}
