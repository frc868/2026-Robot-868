package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.Feeder.Constants.*;

import java.util.function.DoubleSupplier;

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
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/** The rollers for feeding game pieces into the shooter */
@LoggedObject
public class Feeder extends SubsystemBase implements BaseIntake {
    /** The unchanging variables of this mechanism */
    public static final class Constants {
        /** The CAN ID of the motor */
        public static final int CAN_ID = 22;
        /** The CAN bus the motor is on */
        public static final String CAN_BUS = "canivore";

        /** The current limit of the motor */
        public static final Current CURRENT_LIMIT = Amps.of(100);

        /** The direction the motor should spin with positive voltage */
        public static final InvertedValue INVERSION = InvertedValue.CounterClockwise_Positive;

        /** The voltage to run at to move a fuel forward */
        public static final Voltage FORWARD_VOLTAGE = Volts.of(12.0);
        /** The voltage to run at to eject a fuel */
        public static final Voltage REVERSE_VOLTAGE = Volts.of(-1.0);
    }

    /** The motor that drives the feeder */
    @Log
    private final TalonFX motor;

    /** The controller to set a voltage */
    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(false).withUseTimesync(true);

    /** A signal containing the applied voltage of the turret */
    private final StatusSignal<Voltage> voltageSignal;

    /** Initialize the feeder */
    public Feeder() {
        motor = new TalonFX(CAN_ID, CAN_BUS);
        TalonFXConfiguration motorConfig = new TalonFXConfiguration();

        if (RobotBase.isReal()) {
            motorConfig.CurrentLimits
                    .withStatorCurrentLimit(CURRENT_LIMIT)
                    .withStatorCurrentLimitEnable(true);
        }
        motorConfig.MotorOutput
                .withInverted(INVERSION)
                .withNeutralMode(NeutralModeValue.Brake);

        motor.getConfigurator().apply(motorConfig);

        voltageSignal = motor.getMotorVoltage();

        SignalManager.register(CAN_BUS, voltageSignal);
    }

    @Override
    public Command runRollersCommand() {
        return runEnd(
                () -> motor.setControl(voltageRequest.withOutput(FORWARD_VOLTAGE)),
                () -> motor.setControl(voltageRequest.withOutput(Volts.zero())));
    }

    @Override
    public Command reverseRollersCommand() {
        return runEnd(
                () -> motor.setControl(voltageRequest.withOutput(REVERSE_VOLTAGE)),
                () -> motor.setControl(voltageRequest.withOutput(Volts.zero())));
    }

    @Override
    public Command stopRollersCommand() {
        return run(() -> motor.stopMotor());
    }

    /**
     * Run the feeder at a speed
     * 
     * @param speed the speed [-1, 1]
     * @return the command
     */
    public Command setOverridenSpeedCommand(DoubleSupplier speed) {
        return startEnd(
                () -> motor.setControl(voltageRequest.withOutput(speed.getAsDouble() * 12.0)),
                () -> motor.setControl(voltageRequest.withOutput(Volts.zero())));
    }
}