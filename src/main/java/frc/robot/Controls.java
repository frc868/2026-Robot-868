package frc.robot;

import static edu.wpi.first.units.Units.RotationsPerSecond;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;

import static edu.wpi.first.units.Units.Degrees;

import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.Superstructure;
import frc.robot.subsystems.Hopper.HopperFeeder;
import frc.robot.subsystems.Hopper.HopperFloor;
import frc.robot.subsystems.Intake.IntakeLinear;
import frc.robot.subsystems.Intake.IntakeRollers;
import frc.robot.subsystems.Turret.AngleAdjust;
import frc.robot.subsystems.Turret.Flywheel;
import frc.robot.subsystems.Turret.Rotation;
import frc.robot.subsystems.Drivetrain;

public class Controls {
    public static void configureControls(Superstructure superstructure, Drivetrain drivetrain, IntakeRollers intakeRollers, IntakeLinear intakeLinear, HopperFeeder hopperFeeder, HopperFloor hopperFloor, Flywheel flywheel, Rotation rotation, AngleAdjust angleAdjust, int port) {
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
        controller.rightBumper().whileTrue(rotation.moveToArbitraryPositionCommand(() -> Degrees.of(-90)));
        controller.leftBumper().whileTrue(rotation.moveToArbitraryPositionCommand(() -> Degrees.of(90)));
        controller.rightBumper().whileTrue(angleAdjust.moveToArbitraryPositionCommand(() -> Degrees.of(40)));
        controller.leftBumper().whileTrue(angleAdjust.moveToArbitraryPositionCommand(() -> Degrees.of(20)));

        controller.a().whileTrue(drivetrain.setPose(superstructure.getDrivetrainPose().toPose2d().transformBy(new Transform2d(0.01, 0, new Rotation2d()))));
        controller.b().whileTrue(drivetrain.setPose(superstructure.getDrivetrainPose().toPose2d().transformBy(new Transform2d(-0.01, 0, new Rotation2d()))));
        controller.x().whileTrue(drivetrain.setPose(superstructure.getDrivetrainPose().toPose2d().transformBy(new Transform2d(0.0, 0.01, new Rotation2d()))));
        controller.y().whileTrue(drivetrain.setPose(superstructure.getDrivetrainPose().toPose2d().transformBy(new Transform2d(0.01, 0, new Rotation2d()))));
    }
}
