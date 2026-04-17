package frc.robot;

import com.ctre.phoenix6.signals.ControlModeValue;
import com.techhounds.houndutil.houndlog.FaultLogger;
import com.techhounds.houndutil.houndlog.FaultLogger.FaultType;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.subsystems.Climber;
import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.ShooterHood;
import frc.robot.subsystems.Turret;

/**
 * Bindings for HoundBrian, a custom button board we use to zero our subsystems'
 * positions
 */
@LoggedObject
public class HoundBrian {
    /** The button assigned to zero the drivetrain's gyro */
    @Log
    private final DigitalInput drivetrainButton = new DigitalInput(0);
    /** The button assigned to zero the intake's linear extension */
    @Log
    private final DigitalInput intakeButton = new DigitalInput(1);
    /** The button assigned to zero the turret's rotation */
    @Log
    private final DigitalInput turretButton = new DigitalInput(2);
    /** The button assigned to zero the hood's angle */
    @Log
    private final DigitalInput shooterHoodButton = new DigitalInput(3);
    /** The button assigned to zero the climber's extension */
    @Log
    private final DigitalInput climberButton = new DigitalInput(4);
    /** A switch used to coast all motors when flipped */
    @Log
    private final DigitalInput coastSwitch = new DigitalInput(6);

    /** Intitialize the HoundBrian */
    public HoundBrian(Climber climber, Drivetrain drivetrain, Intake intake, Turret turret, ShooterHood shooterHood) {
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
                        shooterHood.coastMotorsCommand()
                // ,climber.coastMotorsCommand()
                ).ignoringDisable(true));

        FaultLogger.register(() -> !coastSwitch.get(), "HoundBrian", "coast switch is ON", FaultType.INFO);
    }
}
