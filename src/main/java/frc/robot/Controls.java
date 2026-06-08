package frc.robot;

import static edu.wpi.first.units.Units.RotationsPerSecond;

import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.hopper.HopperFeeder;
import frc.robot.subsystems.hopper.HopperFloor;
import frc.robot.subsystems.intake.IntakeLinear;
import frc.robot.subsystems.intake.IntakeRollers;
import frc.robot.subsystems.turret.Flywheel;
import frc.robot.subsystems.turret.Rotation;
public class Controls {
    public static void configureControls(IntakeRollers intakeRollers, IntakeLinear intakeLinear, HopperFeeder hopperFeeder, HopperFloor hopperFloor, Flywheel flywheel, Rotation rotation, int port) {
        CommandXboxController controller = new CommandXboxController(port);
        intakeLinear.setDefaultCommand(intakeLinear.moveToCurrentGoalCommand());
        controller.rightBumper().whileTrue(intakeRollers.runRollersCommand());
        controller.leftBumper().whileTrue(intakeRollers.reverseRollersCommand());
        controller.rightBumper().whileTrue(intakeLinear.moveToPositionCommand(() -> IntakeLinear.Constants.POSITIONS.EXTENDED));
        controller.leftBumper().whileTrue(intakeLinear.moveToPositionCommand(() -> IntakeLinear.Constants.POSITIONS.RETRACTED));
        controller.rightBumper().whileTrue(hopperFeeder.runRollersCommand());
        controller.leftBumper().whileTrue(hopperFeeder.reverseRollersCommand());
        controller.rightBumper().whileTrue(hopperFloor.runRollersCommand());
        controller.leftBumper().whileTrue(hopperFloor.reverseRollersCommand());
        controller.rightBumper().whileTrue(flywheel.spinAtVelocityCommand(()->RotationsPerSecond.of(15)));
        controller.leftBumper().whileTrue(flywheel.spinAtVelocityCommand(()->Flywheel.Constants.IDLE_VELOCITY));
    }
}
