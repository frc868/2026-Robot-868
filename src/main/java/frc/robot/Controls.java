package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.techhounds.houndutil.houndlib.oi.CommandVirpilJoystick;

import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.ShooterHood;
import frc.robot.subsystems.Spindex;
import frc.robot.subsystems.Turret;
import frc.robot.subsystems.Vision;

public class Controls {
    public static void configureControls(Drivetrain drivetrain, Vision vision, Turret turret, ShooterHood shooterHood,
            Shooter shooter, Spindex spindex, Intake intake) {
        CommandVirpilJoystick joystick = new CommandVirpilJoystick(0);

        drivetrain.setDefaultCommand(
                drivetrain.teleopDriveCommand(() -> -joystick.getY(), () -> -joystick.getX(),
                        () -> -joystick.getTwist()));

        joystick.redButton().whileTrue(drivetrain.wheelLockCommand());

        joystick.blackThumbButton().onTrue(turret.movePositionDeltaCommand(() -> Degrees.of(90)));

        joystick.pinkieButton().onTrue(turret.movePositionDeltaCommand(() -> Degrees.of(-90)));

        joystick.triggerSoftPress()
                .onTrue(shooterHood.moveToPositionCommand(() -> ShooterHood.Constants.POSITION.MAX));

        joystick.triggerHardPress()
                .onTrue(shooterHood.moveToPositionCommand(() -> ShooterHood.Constants.POSITION.MIN));

        joystick.flipTriggerOut().onTrue(
                shooterHood.resetPositionCommand().ignoringDisable(true)
                        /* .alongWith(drivetrain.resetGyroCommand().ignoringDisable(true)) */
                        .alongWith(turret.resetPositionCommand().ignoringDisable(true)));

        joystick.flipTriggerIn()
                .whileTrue(shooter.spinAtVelocityCommand(() -> RadiansPerSecond.of(Math.PI / 2)));
        joystick.stickButton().whileTrue(shooter.spinAtVelocityCommand(() -> RadiansPerSecond.zero()));

        spindex.setDefaultCommand(spindex.spinAtVelocityCommand(() -> RotationsPerSecond.of(1)));

        joystick.bottomHatButton().whileTrue(
                intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.EXTENDED));

        joystick.centerBottomHatButton()
                .whileTrue(intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.STOW));

        // joystick.blackThumbButton().whileTrue(shooter.setOverridenSpeedCommand(() ->
        // .2));
        // joystick.redButton().whileTrue(shooter.setOverridenSpeedCommand(() -> -.2));
    }
}
