package frc.robot;

import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.subsystems.Climber;
import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.ShooterHood;
import frc.robot.subsystems.Spindex;
import frc.robot.subsystems.Turret;

@LoggedObject
public class HoundBrian {
    @Log
    private final DigitalInput drivetrainButton = new DigitalInput(0);
    @Log
    private final DigitalInput intakeButton = new DigitalInput(1);
    @Log
    private final DigitalInput turretButton = new DigitalInput(2);
    @Log
    private final DigitalInput shooterHoodButton = new DigitalInput(3);
    @Log
    private final DigitalInput climberButton = new DigitalInput(4);
    @Log
    private final DigitalInput coastSwitch = new DigitalInput(6);

    public HoundBrian(Climber climber, Drivetrain drivetrain, Intake intake, Turret turret, ShooterHood shooterHood,
            Shooter shooter,
            Spindex spindex) {
        new Trigger(drivetrainButton::get).negate().and(DriverStation::isDisabled).onTrue(
                drivetrain.resetGyroCommand().ignoringDisable(true));

        new Trigger(intakeButton::get).negate().and(DriverStation::isDisabled).onTrue(
                intake.resetPositionCommand().ignoringDisable(true));

        new Trigger(turretButton::get).negate().and(DriverStation::isDisabled).onTrue(
                turret.resetPositionCommand().ignoringDisable(true));

        new Trigger(shooterHoodButton::get).negate().and(DriverStation::isDisabled).onTrue(
                shooterHood.resetPositionCommand().ignoringDisable(true));

        // new
        // Trigger(climberButton::get).negate().and(DriverStation::isDisabled).onTrue(
        // climber.resetPositionCommand().ignoringDisable(true));

        new Trigger(coastSwitch::get).negate().and(DriverStation::isDisabled).whileTrue(
                Commands.parallel(
                        drivetrain.coastMotorsCommand(),
                        intake.coastMotorsCommand(),
                        turret.coastMotorsCommand(),
                        shooterHood.coastMotorsCommand(),
                        climber.coastMotorsCommand(),
                        shooter.coastMotorsCommand(),
                        spindex.coastMotorsCommand()).ignoringDisable(true));
    }
}
