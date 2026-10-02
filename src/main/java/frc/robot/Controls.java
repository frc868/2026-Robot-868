package frc.robot;

import static edu.wpi.first.units.Units.*;
import static frc.robot.Constants.FieldConstants.*;

import com.techhounds.houndutil.houndlib.Utils;
import com.techhounds.houndutil.houndlib.oi.CommandVirpilAlphaPrime;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.subsystems.*;

/** Bindings for various controller's inputs to robot commands. */
public class Controls {
    /** The controls on the Virpil the driver will mostly use. */
    public static void configureControls(Drivetrain drivetrain, Feeder feeder, Intake intake,
            Shooter shooter, ShooterHood shooterHood, Hopper hopper, Superstructure superstructure, Turret turret,
            ShotCalculator shotCalculator, int port) {
        CommandVirpilAlphaPrime joystick = new CommandVirpilAlphaPrime(port);

        // DRIVETRAIN
        drivetrain.setDefaultCommand(drivetrain.teleopDriveCommand(() -> -joystick.getY() * .6, () -> -joystick.getX() * .6,
                () -> -joystick.getTwist() * .6));

        joystick.centerBottomHatUp().onTrue(drivetrain.controlledRotateCommand(() -> Degrees.zero()));
        joystick.centerBottomHatDown().onTrue(drivetrain.controlledRotateCommand(() -> Degrees.of(180)));
        joystick.centerBottomHatLeft().onTrue(drivetrain.controlledRotateCommand(() -> Degrees.of(90)));
        joystick.centerBottomHatRight().onTrue(drivetrain.controlledRotateCommand(() -> Degrees.of(270)));

        joystick.stickButton().onTrue(drivetrain.resetGyroCommand());

        // drive to alliance HP
        // joystick.centerTopHatRight().whileTrue(drivetrain.driveToPoseCommand(
        // () -> Utils.isRobotRedAlliance() ? INTAKE_FROM_RED_HP :
        // INTAKE_FROM_BLUE_HP));
        // lock to alliance DS line
        // joystick.centerTopHatLeft().whileTrue(drivetrain.lockToLineCommand(
        //         () -> Utils.isRobotRedAlliance() ? RED_DRIVER_STATION_LINE
        //                 : BLUE_DRIVER_STATION_LINE,
        //         () -> Rotation2d.kZero, () -> -joystick.getY(), () -> -joystick.getX()));

        // joystick.bottomHatUp().onTrue(drivetrain.snapToNearestDiagonalCommand());

        // TURRET
        // turret.setDefaultCommand(
        //         Commands.either(
        //                 turret.trackTargetOnTheMoveCommand(() -> shotCalculator.getEffectiveAdaptiveShootingPose()),
        //                 Commands.idle(turret),
        //                 new Trigger(DriverStation::isTeleopEnabled)));

        // INTAKE
        // RobotModeTriggers.teleop().onTrue(
        //         intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.EXTENDED));
        // joystick.blackLeftThumbButton().onTrue(intake.toggleExtensionCommand());
        // joystick.blackRightThumbButton().whileTrue(intake.shuffleCommand());
        // joystick.flipTriggerNeutral().whileTrue(intake.stopRollersCommand());

        // MULTIPLE
        // joystick.triggerSoftPress().or(joystick.triggerHardPress())
        //         .whileTrue(superstructure.prepareAdaptiveShootOnTheMoveCommand());
        // joystick.triggerHardPress().whileTrue(superstructure.feedWhileReadyCommand());
        // joystick.pinkieButton().onTrue(intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.EXTENDED))
        //         .whileTrue(superstructure.feedReverseCommand());

        // joystick.dialHardPress().or(joystick.dialSoftPress()).whileTrue(
        //         superstructure.feedCommand().alongWith(superstructure.prepareAdaptiveShootOnTheMoveCommand()));

        // joystick.triggerSoftPress().or(joystick.triggerHardPress())
        //         .whileTrue(shooter.spinAtVelocityCommand(() -> RPM.of(Shooter.shooterTestingVelocityRPM.get()))
        //                 .alongWith(shooterHood.moveToArbitraryPositionCommand(
        //                         () -> Degrees.of(ShooterHood.shooterHoodTestingAngleDegrees.get())))
        //                 .alongWith(turret
        //                         .trackTargetOnTheMoveCommand(() -> shotCalculator.getEffectiveAdaptiveShootingPose())));

        joystick.triggerSoftPress().or(joystick.triggerHardPress()).whileTrue(shooter.spinAtVelocityCommand(() -> RPM.of(2000)));
        joystick.triggerHardPress().whileTrue(superstructure.feedCommand());
        joystick.centerTopHatLeft().whileTrue(turret.setOverridenSpeedCommand(() -> .2));
        joystick.centerTopHatRight().whileTrue(turret.setOverridenSpeedCommand(() -> -.2));
    }

    /**
     * The controls the driver can use on an Xbox controller should automated
     * features stop working
     */
    public static void configureManualControls(Drivetrain drivetrain, Feeder feeder, Intake intake,
            Shooter shooter, ShooterHood shooterHood, Hopper hopper, Superstructure superstructure, Turret turret,
            ShotCalculator shotCalculator, int port) {
        CommandXboxController controller = new CommandXboxController(port);

        controller.a().onTrue(intake.toggleExtensionCommand());
        controller.b().toggleOnTrue(shooter.spinAtVelocityCommand(() -> RotationsPerSecond.of(2000)));
        controller.x().toggleOnTrue(feeder.runRollersCommand());
        controller.y().toggleOnTrue(hopper.runRollersCommand());
        controller.rightStick()
                .onTrue(intake.resetPositionCommand().ignoringDisable(true)
                        .alongWith(turret.resetPositionCommand().ignoringDisable(true))
                        .alongWith(shooterHood.resetPositionCommand()).ignoringDisable(true)
                        .alongWith(drivetrain.resetGyroCommand())
                        .alongWith(Commands.runOnce(() -> drivetrain.swerve
                                .resetPoseEstimator(Pose2d.kZero))));
    }

    /** Controls on an Xbox controller used only for testing. */
    public static void configureTestingControls(Drivetrain drivetrain, Feeder feeder, Intake intake,
            Shooter shooter, ShooterHood shooterHood, Hopper hopper, Superstructure superstructure, Turret turret,
            ShotCalculator shotCalculator, int port) {
        CommandXboxController controller = new CommandXboxController(port);

        controller.b().onTrue(intake.resetPositionCommand().ignoringDisable(true)
                .alongWith(turret.resetPositionCommand().ignoringDisable(true))
                .alongWith(shooterHood.resetPositionCommand().ignoringDisable(true))
                .alongWith(drivetrain.resetGyroCommand().ignoringDisable(true)));

        controller.x().whileTrue(turret.moveToArbitraryPositionCommand(() -> Degrees.of(-90.0)));

        // controller.back()
        // .whileTrue(turret.coastMotorsCommand().ignoringDisable(true)
        // // .alongWith(intake.coastMotorsCommand().ignoringDisable(true))
        // .alongWith(shooterHood.coastMotorsCommand().ignoringDisable(true)));

        controller.y().whileTrue(superstructure.moveAllToZeroCommand());

        // controller.start().onTrue(Commands.runOnce(SignalLogger::start));
        // controller.back().onTrue(Commands.runOnce(SignalLogger::stop));

        // TURRET
        // controller.povUp().whileTrue(turret.sysIdDynamicCommand(Direction.kForward));
        // controller.povDown().whileTrue(turret.sysIdDynamicCommand(Direction.kReverse));
        // controller.povRight().whileTrue(turret.sysIdQuasistaticCommand(Direction.kForward));
        // controller.povLeft().whileTrue(turret.sysIdQuasistaticCommand(Direction.kReverse));
        // controller.leftBumper().whileTrue(turret.setOverridenSpeedCommand(() ->
        // -0.33));
        // controller.rightBumper().whileTrue(turret.setOverridenSpeedCommand(() ->
        // 0.33));

        // HOPPER
        // controller.leftBumper().whileTrue(hopper.reverseRollersCommand());
        // controller.rightBumper().whileTrue(hopper.runRollersCommand());

        // INTAKE LINEAR
        // controller.povUp().whileTrue(intake.sysIdDynamicCommand(Direction.kForward));
        // controller.povDown().whileTrue(intake.sysIdDynamicCommand(Direction.kReverse));
        // controller.povRight().whileTrue(intake.sysIdQuasistaticCommand(Direction.kForward));
        // controller.povLeft().whileTrue(intake.sysIdQuasistaticCommand(Direction.kReverse));
        // controller.leftBumper().whileTrue(intake.setOverridenSpeedCommand(() ->
        // -.3));
        // controller.rightBumper().whileTrue(intake.setOverridenSpeedCommand(() ->
        // .3));
        // controller.a().whileTrue(intake.runRollersCommand());

        // SHOOTER HOOD
        // controller.povUp().whileTrue(shooterHood.sysIdDynamicCommand(Direction.kForward));
        // controller.povDown().whileTrue(shooterHood.sysIdDynamicCommand(Direction.kReverse));
        // controller.povRight().whileTrue(shooterHood.sysIdQuasistaticCommand(Direction.kForward));
        // controller.povLeft().whileTrue(shooterHood.sysIdQuasistaticCommand(Direction.kReverse));
        // controller.leftBumper().whileTrue(shooterHood.setOverridenSpeedCommand(() ->
        // -.3));
        // controller.rightBumper().whileTrue(shooterHood.setOverridenSpeedCommand(() ->
        // .3));

        // SHOOTER FLYWHEEL
        // controller.povUp().whileTrue(shooter.sysIdDynamicCommand(Direction.kForward));
        // controller.povDown().whileTrue(shooter.sysIdDynamicCommand(Direction.kReverse));
        // controller.povRight().whileTrue(shooter.sysIdQuasistaticCommand(Direction.kForward));
        // controller.povLeft().whileTrue(shooter.sysIdQuasistaticCommand(Direction.kReverse));
        // controller.leftBumper().whileTrue(shooter.setOverridenSpeedCommand(() ->
        // -.3));
        // controller.rightBumper().whileTrue(shooter.setOverridenSpeedCommand(() ->
        // .3));

        // FEEDER
        // controller.leftBumper().whileTrue(feeder.reverseRollersCommand());
        // controller.rightBumper().whileTrue(feeder.runRollersCommand());

        // DRIVETRAIN DRIVE
        // controller.povUp().whileTrue(drivetrain.sysIdDriveDynamicCommand(Direction.kForward));
        // controller.povDown().whileTrue(drivetrain.sysIdDriveDynamicCommand(Direction.kReverse));
        // controller.povRight().whileTrue(drivetrain.sysIdDriveQuasistaticCommand(Direction.kForward));
        // controller.povLeft().whileTrue(drivetrain.sysIdDriveQuasistaticCommand(Direction.kReverse));

        // DRIVETRAIN STEER
        // controller.povUp().whileTrue(drivetrain.sysIdSteerDynamicCommand(Direction.kForward));
        // controller.povDown().whileTrue(drivetrain.sysIdSteerDynamicCommand(Direction.kReverse));
        // controller.povRight().whileTrue(drivetrain.sysIdSteerQuasistaticCommand(Direction.kForward));
        // controller.povLeft().whileTrue(drivetrain.sysIdSteerQuasistaticCommand(Direction.kReverse));
    }
}
