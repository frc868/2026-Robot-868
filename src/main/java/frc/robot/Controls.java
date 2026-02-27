package frc.robot;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;

import com.techhounds.houndutil.houndlib.oi.CommandVirpilJoystick;

import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.ShooterHood;
import frc.robot.subsystems.Spindex;
import frc.robot.subsystems.Turret;
import frc.robot.subsystems.Vision;

public class Controls {
    public static void configureControls(Drivetrain drivetrain, Vision vision, Turret turret, ShooterHood shooterHood, Shooter shooter, Spindex spindex) {
        CommandVirpilJoystick joystick = new CommandVirpilJoystick(0);

        drivetrain.setDefaultCommand(drivetrain.teleopDriveCommand(() -> -joystick.getY(), () -> -joystick.getX(),
                () -> -joystick.getTwist()));

        joystick.redButton().whileTrue(drivetrain.wheelLockCommand());

        joystick.blackThumbButton().onTrue(turret.movePositionDeltaCommand(() -> Degrees.of(90)));

        joystick.pinkieButton().onTrue(turret.movePositionDeltaCommand(() -> Degrees.of(-90)));

        joystick.triggerSoftPress().onTrue(shooterHood.moveToPositionCommand(() -> ShooterHood.Constants.POSITION.MAX));

        joystick.triggerHardPress().onTrue(shooterHood.moveToPositionCommand(() -> ShooterHood.Constants.POSITION.MIN));

        joystick.flipTriggerOut().onTrue(
                shooterHood.resetPositionCommand().ignoringDisable(true)
                /*.alongWith(drivetrain.resetGyroCommand().ignoringDisable(true))*/
                .alongWith(turret.resetPositionCommand().ignoringDisable(true)));

        joystick.flipTriggerIn().whileTrue(shooter.spinAtVelocityCommand(() -> RadiansPerSecond.of(Math.PI / 2)));
        joystick.stickButton().whileTrue(shooter.spinAtVelocityCommand(() -> RadiansPerSecond.zero()));

        joystick.bottomHatButton().whileTrue(spindex.spinAtVelocityCommand(() -> DegreesPerSecond.of(1)));
        joystick.centerBottomHatButton().whileTrue(spindex.spinAtVelocityCommand(() -> DegreesPerSecond.of(-1)));
    }
}
