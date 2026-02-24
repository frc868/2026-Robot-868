package frc.robot;

import static edu.wpi.first.units.Units.Degrees;

import com.techhounds.houndutil.houndlib.oi.CommandVirpilJoystick;

import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.ShooterHood;
import frc.robot.subsystems.Turret;
import frc.robot.subsystems.Vision;

public class Controls {
    public static void configureControls(Drivetrain drivetrain, Vision vision, Turret turret, ShooterHood shooterHood){ {
        CommandVirpilJoystick joystick = new CommandVirpilJoystick(0);

        drivetrain.setDefaultCommand(drivetrain.teleopDriveCommand(() -> -joystick.getY(), () -> -joystick.getX(),
                () -> -joystick.getTwist()));

        joystick.redButton().whileTrue(drivetrain.wheelLockCommand());

        joystick.blackThumbButton().onTrue(turret.movePositionDeltaCommand(() -> Degrees.of(90)));

        joystick.pinkieButton().onTrue(turret.movePositionDeltaCommand(() -> Degrees.of(-90)));

        joystick.triggerSoftPress().onTrue(shooterHood.movePositionDeltaCommand(() -> Degrees.of(10)));

        joystick.triggerHardPress().onTrue(shooterHood.movePositionDeltaCommand(() -> Degrees.of(-10)));
    }
}
}
