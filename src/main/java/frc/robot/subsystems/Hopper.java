package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.Hopper.Constants.*;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.subsystems.BaseIntake;
import com.techhounds.houndutil.houndlog.SignalManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/** The rolling hopper floor of the robot */
@LoggedObject
public class Hopper extends SubsystemBase implements BaseIntake {
    /** The unchanging variables of this mechanism */
    public static final class Constants {
        /** The CAN ID of the motor */
        public static final int CAN_ID = 1;
        /** THe CAN bus the motor is on */
        public static final String CAN_BUS = "canivore";

        /** The current limit of the motors */
        public static final Current CURRENT_LIMIT = Amps.of(80);

        /** The direction the motor should spin with positive voltage */
        public static final InvertedValue INVERSION = InvertedValue.CounterClockwise_Positive;

        /** The voltage the hopper will run at when the robot is intaking */
        public static final Voltage INTAKING_VOLTAGE = Volts.of(0.0);
        /** The voltage the hopper will run at when feeding the shooter */
        public static final Voltage FEEDING_VOLTAGE = Volts.of(12.0);
        /** The voltage the hopper will run at when agitating the fuel */
        public static final Voltage AGITATE_VOLTAGE = Volts.of(8.0);
        /** The voltage the hopper will run at when reversing */
        public static final Voltage REVERSE_VOLTAGE = Volts.of(-9.0);
    }

    /** The motor that drives the hopper */
    @Log
    private final TalonFX motor;

    /** The controller to set a voltage */
    private final VoltageOut voltageRequest = new VoltageOut(0.0).withEnableFOC(true).withUseTimesync(true);

    /** A signal containing the applied voltage of the motor */
    private final StatusSignal<Voltage> voltageSignal;

    /** Initialize the hopper */
    public Hopper() {
        motor = new TalonFX(CAN_ID, CAN_BUS);
        TalonFXConfiguration motorConfig = new TalonFXConfiguration();

        if (RobotBase.isReal()) {
            motorConfig.CurrentLimits
                    .withStatorCurrentLimit(CURRENT_LIMIT)
                    .withStatorCurrentLimitEnable(true)
                    .withSupplyCurrentLimit(Amps.of(40.0))
                    .withSupplyCurrentLimitEnable(true);
        }
        motorConfig.MotorOutput
                .withInverted(INVERSION)
                .withNeutralMode(NeutralModeValue.Coast);


        motor.getConfigurator().apply(motorConfig);

        voltageSignal = motor.getMotorVoltage();

        SignalManager.register(CAN_BUS, voltageSignal);

        // setDefaultCommand(runRollersSlowCommand());
    }

    @Override
    public Command runRollersCommand() {
        return runEnd(
                () -> motor.setControl(voltageRequest.withOutput(FEEDING_VOLTAGE)),
                () -> motor.stopMotor()).withName("hopper.runRollers");
    }

    /**
     * Creates a command that spins the rollers slowly. Used to get Fuel away from
     * the intake while intaking.
     * 
     * @return the command
     */
    public Command runRollersSlowCommand() {
        return runEnd(
                () -> motor.setControl(voltageRequest.withOutput(INTAKING_VOLTAGE)),
                () -> motor.stopMotor()).withName("hopper.runRollersSlow");
    }

    @Override
    public Command reverseRollersCommand() {
        return runEnd(
                () -> motor.setControl(voltageRequest.withOutput(REVERSE_VOLTAGE)),
                () -> motor.stopMotor()).withName("hopper.reverseRollers");
    }

    @Override
    public Command stopRollersCommand() {
        return run(() -> motor.stopMotor()).withName("hopper.stopRollers");
    }

    public Command runRollersWithAgitationCommand() {
        return Commands.sequence(
            runRollersCommand().asProxy(),
            Commands.waitSeconds(1.0),
            runEnd(
                () -> motor.setControl(voltageRequest.withOutput(AGITATE_VOLTAGE)),
                () -> motor.stopMotor()).asProxy()).withName("hopper.runRollersWithAgitation");
    }
}