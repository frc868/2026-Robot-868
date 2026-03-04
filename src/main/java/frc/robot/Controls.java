package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.techhounds.houndutil.houndlib.oi.CommandVirpilJoystick;

import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.Feeder;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.ShooterHood;
import frc.robot.subsystems.Spindex;
import frc.robot.subsystems.Superstructure;
import frc.robot.subsystems.Turret;

public class Controls {
        public static void configureControls(Superstructure superstructure, Drivetrain drivetrain, Turret turret,
                        ShooterHood shooterHood, Shooter shooter,
                        Spindex spindex, Intake intake, Feeder feeder) {
                CommandVirpilJoystick joystick = new CommandVirpilJoystick(0);

                drivetrain.setDefaultCommand(
                                drivetrain.teleopDriveCommand(() -> -joystick.getY(), () -> -joystick.getX(),
                                                () -> -joystick.getTwist()));

                shooter.setDefaultCommand(shooter.spinAtVelocityCommand(() -> Shooter.Constants.IDLE_VELOCITY));

                spindex.setDefaultCommand(spindex.spinAtVelocityCommand(() -> Spindex.Constants.IDLE_VELOCITY));

                intake.setDefaultCommand(intake.runRollersCommand());
                intake.isStowed.whileTrue(intake.stopRollersCommand());
                joystick.blackThumbButton().onTrue(superstructure.toggleIntakeExtensionCommand());

                joystick.triggerSoftPress().whileTrue(shooter.spinAtVelocityCommand(() -> RotationsPerSecond.of(20)));
                joystick.triggerHardPress().whileTrue(
                                shooter.spinAtVelocityCommand(() -> RotationsPerSecond.of(20))
                                                .alongWith(feeder.runRollersCommand())
                                                .alongWith(spindex.spinAtVelocityCommand(
                                                                () -> Spindex.Constants.SHOOT_VELOCITY)));
                // FIXME once math is mathing remove above hardcoded value

                joystick.redButton()
                                .whileTrue(turret.moveToPositionCommand(() -> Turret.Constants.POSITION.STOW)
                                                .alongWith(shooterHood.moveToPositionCommand(
                                                                () -> ShooterHood.Constants.POSITION.STOW)));

                joystick.centerTopHatUp().whileTrue(drivetrain.controlledRotateCommand(() -> Degrees.zero()));
                joystick.centerTopHatRight().whileTrue(drivetrain.controlledRotateCommand(() -> Degrees.of(90)));
                joystick.centerTopHatDown().whileTrue(drivetrain.controlledRotateCommand(() -> Degrees.of(180)));
                joystick.centerTopHatLeft().whileTrue(drivetrain.controlledRotateCommand(() -> Degrees.of(270)));

                // joystick.button(15).whileTrue(drivetrain.controlledRotateCommand(() ->
                // Degrees.zero())); // centerBottomHatUp
                // joystick.button(18).whileTrue(drivetrain.controlledRotateCommand(() ->
                // Degrees.of(90))); // centerBottomHatRight
                // joystick.button(17).whileTrue(drivetrain.controlledRotateCommand(() ->
                // Degrees.of(180))); // centerBottomHatDown
                // joystick.button(16).whileTrue(drivetrain.controlledRotateCommand(() ->
                // Degrees.of(270))); // centerBottomHatLeft
        }

        public static void configureTestingControls(Drivetrain drivetrain, Turret turret, ShooterHood shooterHood,
                        Shooter shooter, Spindex spindex, Intake intake, Feeder feeder, Superstructure superstructure) {
                CommandXboxController controller = new CommandXboxController(5);

                controller.b()
                                .onTrue(drivetrain.resetGyroCommand().ignoringDisable(true)
                                                .alongWith(intake.resetPositionCommand().ignoringDisable(true))
                                                .alongWith(turret.resetPositionCommand().ignoringDisable(true))
                                                .alongWith(shooterHood.resetPositionCommand()).ignoringDisable(true));

                // TURRET
                // controller.povUp().whileTrue(turret.sysIdDynamicCommand(Direction.kForward));
                // controller.povDown().whileTrue(turret.sysIdDynamicCommand(Direction.kReverse));
                // controller.povRight().whileTrue(turret.sysIdQuasistaticCommand(Direction.kForward));
                // controller.povLeft().whileTrue(turret.sysIdQuasistaticCommand(Direction.kReverse));
                // controller.leftBumper().whileTrue(turret.setOverridenSpeedCommand(() ->
                // -.3));
                // controller.rightBumper().whileTrue(turret.setOverridenSpeedCommand(() ->
                // .3));

                // SPINDEX
                // controller.povUp().whileTrue(spindex.sysIdDynamicCommand(Direction.kForward));
                // controller.povDown().whileTrue(spindex.sysIdDynamicCommand(Direction.kReverse));
                // controller.povRight().whileTrue(spindex.sysIdQuasistaticCommand(Direction.kForward));
                // controller.povLeft().whileTrue(spindex.sysIdQuasistaticCommand(Direction.kReverse));
                // controller.leftBumper().whileTrue(spindex.setOverridenSpeedCommand(() ->
                // -.3));
                // controller.rightBumper().whileTrue(spindex.setOverridenSpeedCommand(() ->
                // .3));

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
                // controller.leftBumper().whileTrue(shooter.spinAtVelocityCommand(() ->
                // RotationsPerSecond.of(3000)));
                // controller.rightBumper().whileTrue(shooter.spinAtVelocityCommand(() ->
                // RotationsPerSecond.of(-3000)));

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

                // drivetrain.setDefaultCommand(drivetrain.teleopDriveCommand(() -> -controller.getLeftY(),
                //                 () -> -controller.getLeftX(), () -> -controller.getRightX()));

                // intake.setDefaultCommand(intake.stopRollersCommand());
                // intake.isStowed.negate().whileTrue(intake.runRollersCommand());
                // controller.a().onTrue(superstructure.toggleIntakeExtensionCommand());

                // controller.x()
                //                 .whileTrue(shooterHood.moveToPositionCommand(() -> ShooterHood.Constants.POSITION.STOW)
                //                                 .alongWith(intake.moveToPositionCommand(
                //                                                 () -> Intake.Constants.LINEAR.POSITION.STOW)));

                // controller.leftBumper().whileTrue(
                //                 feeder.runRollersCommand().alongWith(spindex.setOverridenSpeedCommand(() -> .3)));

                // controller.rightBumper().whileTrue(shooter.spinAtVelocityCommand(() -> RotationsPerSecond.of(5)));

                // controller.povLeft().whileTrue(turret.setOverridenSpeedCommand(() -> -.3));
                // controller.povRight().whileTrue(turret.setOverridenSpeedCommand(() -> .3));

        }
}
