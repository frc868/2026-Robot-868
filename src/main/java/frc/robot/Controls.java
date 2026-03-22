package frc.robot;

import static edu.wpi.first.units.Units.*;

import java.util.Map;

import com.techhounds.houndutil.houndlib.Utils;
import com.techhounds.houndutil.houndlib.oi.CommandVirpilAlphaPrime;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.subsystems.Climber;
import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.Feeder;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.ShooterHood;
import frc.robot.subsystems.ShotCalculator;
import frc.robot.subsystems.Spindex;
import frc.robot.subsystems.Superstructure;
import frc.robot.subsystems.Turret;

public class Controls {
    /** Which subsystem to take manual control of */
    static int subsystemSelector = 0; // 0 = intake, 1 = spindex, 2 = feeder, 3 = turret

    /** The controls on the Virpil the driver will mostly use */
    public static void configureControls(Drivetrain drivetrain, Feeder feeder, Intake intake, Shooter shooter,
            ShooterHood shooterHood, Spindex spindex, Superstructure superstructure, Turret turret, int port,
            ShotCalculator shotCalculator, Climber climber) {
        CommandVirpilAlphaPrime joystick = new CommandVirpilAlphaPrime(port);

        drivetrain.setDefaultCommand(drivetrain.teleopDriveCommand(() -> -joystick.getY(), () -> -joystick.getX(),
                () -> -joystick.getTwist()));

        shooter.setDefaultCommand(shooter.spinAtVelocityCommand(() -> Shooter.Constants.IDLE_VELOCITY));
        shooterHood.setDefaultCommand(
                shooterHood.moveToPositionCommand(() -> ShooterHood.Constants.POSITION.STOW));
        intake.setDefaultCommand(intake.moveToCurrentGoalCommand().alongWith(intake.runRollersCommand()));
        turret.setDefaultCommand(turret.trackTargetInPlaceCommand(() -> shotCalculator.getAdaptiveShootingPose()));
        
        superstructure.isPassing.whileTrue(turret.trackTargetOnTheMoveCommand(() -> shotCalculator.getNearestAlliancePassingPose()));

        joystick.blackRightThumbButton().whileTrue(intake.toggleExtensionCommand());
        joystick.pinkieButton().onTrue(intake.unbindCommand());
        joystick.blackLeftThumbButton().whileTrue(
                intake.reverseRollersCommand().alongWith(Commands.runOnce(() -> intake.runRollersCommand().cancel())));

        joystick.dialSoftPress().or(joystick.dialHardPress()).whileTrue(spindex.setOverridenSpeedCommand(() -> -0.5));

        joystick.triggerSoftPress().or(joystick.triggerHardPress()).and(superstructure.isPassing)
                .whileTrue(superstructure.preparePassingOnTheMoveCommand());
        joystick.triggerSoftPress().or(joystick.triggerHardPress()).and(superstructure.isPassing.negate())
                .whileTrue(superstructure.prepareAdaptiveShootInPlaceCommand());
        joystick.triggerHardPress()
                .whileTrue(superstructure.feedCommand()
                        .alongWith(Commands.waitSeconds(1.5).andThen(intake.shuffleCommand())
                                .onlyIf(superstructure.isPassing.negate())))
                .onFalse(intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.EXTENDED));

        // TODO controlled rotate to nearest diagonal

        new Trigger(DriverStation::isTeleopEnabled).onTrue(intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.EXTENDED));

        // drive to alliance HP
        joystick.centerTopHatRight()
                .whileTrue(drivetrain.driveToPoseCommand(
                        () -> Utils.shouldFlipValueToRed()
                                ? Constants.FieldConstants.INTAKE_FROM_RED_HP
                                : Constants.FieldConstants.INTAKE_FROM_BLUE_HP)
                        .until(joystick.centerTopHatButton()));
        // lock to alliance DS line
        joystick.centerTopHatLeft().whileTrue(drivetrain.lockToLineCommand(
                () -> Utils.shouldFlipValueToRed() ? Constants.FieldConstants.RED_DRIVER_STATION_LINE
                        : Constants.FieldConstants.BLUE_DRIVER_STATION_LINE,
                () -> Utils.shouldFlipValueToRed()
                        ? Constants.FieldConstants.RED_DRIVER_STATION_LINE.getRotation()
                        : Constants.FieldConstants.BLUE_DRIVER_STATION_LINE.getRotation(),
                () -> -joystick.getX(), () -> -joystick.getY()).until(joystick.centerTopHatButton()));

        // joystick.topRightHatUp().whileTrue(climber.setOverridenSpeedCommand(() ->
        // 0.3));
        // joystick.topRightHatDown().whileTrue(climber.setOverridenSpeedCommand(() ->
        // -0.3));

        // joystick.triggerSoftPress().or(joystick.triggerHardPress())
        // .whileTrue(shooter.spinAtVelocityCommand(() ->
        // RPM.of(Shooter.shooterTestingVelocityRPM.get()))
        // .alongWith(shooterHood.moveToArbitraryPositionCommand(
        // () -> Degrees.of(ShooterHood.shooterHoodTestingAngleDegrees.get()))));

        joystick.centerBottomHatUp().onTrue(drivetrain.controlledRotateCommand(() -> Degrees.zero()));
        joystick.centerBottomHatRight().onTrue(drivetrain.controlledRotateCommand(() -> Degrees.of(270)));
        joystick.centerBottomHatDown().onTrue(drivetrain.controlledRotateCommand(() -> Degrees.of(180)));
        joystick.centerBottomHatLeft().onTrue(drivetrain.controlledRotateCommand(() -> Degrees.of(90)));

        joystick.stickButton().onTrue(drivetrain.resetGyroCommand()
                .alongWith(Commands.runOnce(() -> drivetrain.swerve.resetPoseEstimator(Pose2d.kZero))));
    }

    /**
     * The controls the driver can use on an Xbox controller should automated
     * features stop working
     */
    public static void configureManualControls(Drivetrain drivetrain, Feeder feeder, Intake intake, Shooter shooter,
            ShooterHood shooterHood, Spindex spindex, Superstructure superstructure, Turret turret, int port) {
        CommandXboxController controller = new CommandXboxController(port);

        controller.a().onTrue(intake.toggleExtensionCommand());
        controller.b().toggleOnTrue(shooter.spinAtVelocityCommand(() -> RotationsPerSecond.of(2000)));
        controller.x().toggleOnTrue(feeder.runRollersCommand());
        controller.y().toggleOnTrue(spindex.runCommand());
        controller.rightStick()
                .onTrue(intake.resetPositionCommand().ignoringDisable(true)
                        .alongWith(turret.resetPositionCommand().ignoringDisable(true))
                        .alongWith(shooterHood.resetPositionCommand()).ignoringDisable(true)
                        .alongWith(drivetrain.resetGyroCommand())
                        .alongWith(Commands.runOnce(() -> drivetrain.swerve
                                .resetPoseEstimator(Pose2d.kZero))));

        controller.leftBumper()
                .onTrue(Commands.runOnce(() -> subsystemSelector = (subsystemSelector - 1 + 4) % 4));
        controller.rightBumper()
                .onTrue(Commands.runOnce(() -> subsystemSelector = (subsystemSelector - 1 + 4) % 4));

        controller.start().whileFalse(
                Commands.select(
                        Map.of(
                                0,
                                intake.setOverridenSpeedCommand(
                                        () -> -controller.getLeftY()),
                                1,
                                spindex.setOverridenSpeedCommand(
                                        () -> -controller.getLeftY()),
                                2,
                                feeder.setOverridenSpeedCommand(
                                        () -> -controller.getLeftY()),
                                3,
                                turret.setOverridenSpeedCommand(
                                        () -> -controller.getLeftY())),
                        () -> subsystemSelector));

        controller.start().whileTrue(
                Commands.select(
                        Map.of(
                                0,
                                intake.setOverridenSpeedCommand(
                                        () -> -controller.getLeftY() * .5),
                                1,
                                spindex.setOverridenSpeedCommand(
                                        () -> -controller.getLeftY() * .5),
                                2,
                                feeder.setOverridenSpeedCommand(
                                        () -> -controller.getLeftY() * .5),
                                3,
                                turret.setOverridenSpeedCommand(
                                        () -> -controller.getLeftY() * .5)),
                        () -> subsystemSelector));
    }

    /** Controls on an Xbox controller used only for testing */
    public static void configureTestingControls(Drivetrain drivetrain, Feeder feeder, Intake intake, Shooter shooter,
            ShooterHood shooterHood, Spindex spindex, Superstructure superstructure, Turret turret, int port) {
        CommandXboxController controller = new CommandXboxController(port);

        controller.b().onTrue(intake.resetPositionCommand().ignoringDisable(true)
                .alongWith(turret.resetPositionCommand().ignoringDisable(true))
                .alongWith(shooterHood.resetPositionCommand().ignoringDisable(true))
                .alongWith(drivetrain.resetGyroCommand().ignoringDisable(true)));

        controller.back()
                .whileTrue(turret.coastMotorsCommand().ignoringDisable(true)
                        .alongWith(intake.coastMotorsCommand().ignoringDisable(true))
                        .alongWith(shooterHood.coastMotorsCommand().ignoringDisable(true)));

        controller.x().whileTrue(intake.setOverridenSpeedCommand(() -> .25));
        controller.y().whileTrue(intake.setOverridenSpeedCommand(() -> -.25));

        // controller.start().onTrue(Commands.runOnce(SignalLogger::start));
        // controller.back().onTrue(Commands.runOnce(SignalLogger::stop));

        // controller.leftBumper().whileTrue(shooter.spinAtVelocityCommand(() ->
        // RPM.of(2000)));
        // TURRET
        // controller.povUp().whileTrue(turret.sysIdDynamicCommand(Direction.kForward));
        // controller.povDown().whileTrue(turret.sysIdDynamicCommand(Direction.kReverse));
        // controller.povRight().whileTrue(turret.sysIdQuasistaticCommand(Direction.kForward));
        // controller.povLeft().whileTrue(turret.sysIdQuasistaticCommand(Direction.kReverse));
        // controller.leftBumper().whileTrue(turret.setOverridenSpeedCommand(() ->
        // -0.33));
        // controller.rightBumper().whileTrue(turret.setOverridenSpeedCommand(() ->
        // 0.33));
        // controller.x().whileTrue(turret.setOverridenSpeedCommand(() -> -1.0));
        // controller.y().whileTrue(turret.setOverridenSpeedCommand(() -> 1.0));
        // controller.leftBumper().onTrue(turret.moveToArbitraryPositionCommand(() ->
        // Degrees.of(180)));
        // controller.rightBumper().onTrue(turret.moveToArbitraryPositionCommand(() ->
        // Degrees.of(-180)));

        // SPINDEX
        // controller.povUp().whileTrue(spindex.sysIdDynamicCommand(Direction.kForward));
        // controller.povDown().whileTrue(spindex.sysIdDynamicCommand(Direction.kReverse));
        // controller.povRight().whileTrue(spindex.sysIdQuasistaticCommand(Direction.kForward));
        // controller.povLeft().whileTrue(spindex.sysIdQuasistaticCommand(Direction.kReverse));
        // controller.leftBumper().whileTrue(spindex.setOverridenSpeedCommand(() ->
        // controller.getRightY()));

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
        // controller.leftBumper().onTrue(shooterHood.moveToArbitraryPositionCommand(()
        // -> Degrees.of(35)));
        // controller.rightBumper().onTrue(shooterHood.moveToPositionCommand(() ->
        // ShooterHood.Constants.POSITION.STOW));

        // SHOOTER FLYWHEEL
        // controller.povUp().whileTrue(shooter.sysIdDynamicCommand(Direction.kForward));
        // controller.povDown().whileTrue(shooter.sysIdDynamicCommand(Direction.kReverse));
        // controller.povRight().whileTrue(shooter.sysIdQuasistaticCommand(Direction.kForward));
        // controller.povLeft().whileTrue(shooter.sysIdQuasistaticCommand(Direction.kReverse));
        // // controller.leftBumper().whileTrue(shooter.spinAtVelocityCommand(() ->
        // // RotationsPerSecond.of(3000)));
        // controller.rightBumper().whileTrue(
        // shooter.spinAtVelocityCommand(() ->
        // RPM.of(shooterTestingVelocityRPM.get())));
        // controller.leftBumper().onTrue(
        // shooterHood.moveToArbitraryPositionCommand(() ->
        // Degrees.of(shooterHoodTestingAngleDegrees.get())));

        // FEEDER
        // controller.a().whileTrue(feeder.runRollersCommand());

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

        // drivetrain.setDefaultCommand(drivetrain.teleopDriveCommand(() ->
        // -controller.getLeftY(),
        // () -> -controller.getLeftX(), () -> -controller.getRightX()));

        // intake.setDefaultCommand(intake.stopRollersCommand());
        // intake.isStowed.negate().whileTrue(intake.runRollersCommand());
        // controller.a().onTrue(superstructure.toggleIntakeExtensionCommand());

        // controller.x()
        // .whileTrue(shooterHood.moveToPositionCommand(() ->
        // ShooterHood.Constants.POSITION.STOW)
        // .alongWith(intake.moveToPositionCommand(
        // () -> Intake.Constants.LINEAR.POSITION.STOW)));

        // controller.leftBumper().whileTrue(
        // feeder.runRollersCommand().alongWith(spindex.setOverridenSpeedCommand(() ->
        // .3)));

        // controller.rightBumper().whileTrue(shooter.spinAtVelocityCommand(() ->
        // RotationsPerSecond.of(5)));

        // controller.povLeft().whileTrue(turret.setOverridenSpeedCommand(() -> -.3));
        // controller.povRight().whileTrue(turret.setOverridenSpeedCommand(() -> .3));

    }
}
