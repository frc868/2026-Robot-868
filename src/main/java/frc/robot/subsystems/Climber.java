package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.Utils;
import com.techhounds.houndutil.houndlib.subsystems.BaseLinearMechanism;
import com.techhounds.houndutil.houndlog.SignalManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Climber.Constants.POSITION;
import frc.robot.subsystems.Intake.Constants.LINEAR;

import static frc.robot.subsystems.Climber.Constants.*;

import java.util.function.Supplier;

@LoggedObject
public class Climber extends SubsystemBase implements BaseLinearMechanism<POSITION> {
    public static final class Constants {
        public static enum POSITION {
            ZERO(Inches.of(0.0)),
            STOW(ZERO.value),
            MIN(ZERO.value),
            MAX(Inches.of(7.0));

            public final Distance value;

            private POSITION(Distance value) {
                this.value = value;
            }
        }

        /** The CAN ID of the motor */
        public static final int CAN_ID = 4;
        /** The CAN bus of the motor */
        public static final String CAN_BUS = "canivore";

        /** The current limit of the motor */
        public static final Current CURRENT_LIMIT = Amps.of(40);

        /** The gear ratio between the motor and the spool */
        public static final double GEAR_RATIO = 27.0 / 1.0;
        /** The direction the motor should spin with positive voltage */
        public static final InvertedValue INVERSION = InvertedValue.CounterClockwise_Positive;

        /** The S gain for the climber extension */
        public static final double kS = RobotBase.isReal() ? 0.0 : 0.0;
        /** The V gain for the climber extension */
        public static final double kV = RobotBase.isReal() ? 0.0 : 0.0;
        /** The G gain for the climber extension */
        public static final double kG = RobotBase.isReal() ? 0.0 : 0.0;
        /** The A gain for the climber extension */
        public static final double kA = RobotBase.isReal() ? 0.0 : 0.0;

        /** The P gain for the climber extension */
        public static final double kP = RobotBase.isReal() ? 0.0 : 0.0;
        /** The I gain for the climber extension */
        public static final double kI = RobotBase.isReal() ? 0.0 : 0.0;
        /** The D gain for the climber extension */
        public static final double kD = RobotBase.isReal() ? 0.0 : 0.0;

        /** The diameter of the string spool */
        public static final Distance DRUM_DIAMETER = Inches.of(1.75);
        /** The circumference of the string spool */
        public static final Distance DRUM_CIRCUMFERENCE = DRUM_DIAMETER.times(Math.PI);
    }

    /** The motor that drives climber */
    @Log
    private final TalonFX motor;

    /** The controller to set a voltage */
    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true).withUseTimesync(true);

    /** A signal containing the angle of the spool */
    private final StatusSignal<Angle> positionSignal;
    /** A signal containing the velocity of the spool */
    private final StatusSignal<AngularVelocity> velocitySignal;
    /** A signal containing the acceleration of the spool */
    private final StatusSignal<AngularAcceleration> accelerationSignal;
    /** A signal containing the applied voltage of the spool */
    private final StatusSignal<Voltage> voltageSignal;

    /** The position for the climber to target */
    @Log
    private Distance goalPosition = LINEAR.POSITION.ZERO.value;

    /** Intialize the climber */
    public Climber() {
        motor = new TalonFX(CAN_ID, CAN_BUS);

        TalonFXConfiguration motorConfig = new TalonFXConfiguration();

        if (RobotBase.isReal()) {
            motorConfig.CurrentLimits
                    .withStatorCurrentLimit(CURRENT_LIMIT)
                    .withStatorCurrentLimitEnable(true);
        }

        motorConfig.MotorOutput.withInverted(INVERSION);
        motorConfig.MotorOutput.withNeutralMode(NeutralModeValue.Brake);

        motor.getConfigurator().apply(motorConfig);

        positionSignal = motor.getPosition();
        velocitySignal = motor.getVelocity();
        accelerationSignal = motor.getAcceleration();
        voltageSignal = motor.getMotorVoltage();

        SignalManager.register(CAN_BUS, positionSignal, velocitySignal, accelerationSignal, voltageSignal);
    }

    @Override
    public Distance getPosition() {
        return Meters.of(positionSignal.getValue().in(Rotations) * DRUM_CIRCUMFERENCE.in(Meters));
    }

    @Override
    public void resetPosition() {
        motor.setPosition(POSITION.ZERO.value.in(Meters) / DRUM_CIRCUMFERENCE.in(Meters));
    }

    @Override
    public void setVoltage(Voltage voltage) {
        motor.setControl(
                voltageRequest.withOutput(Utils.applySoftStops(Volts.of(MathUtil.clamp(voltage.in(Volts), -12.0, 12.0)),
                        getPosition(), POSITION.MIN.value, POSITION.MAX.value)));
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'moveToCurrentGoalCommand'");
    }

    @Override
    public Command moveToPositionCommand(Supplier<POSITION> goalPositionSupplier) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'moveToPositionCommand'");
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Distance> goalPositionSupplier) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'moveToArbitraryPositionCommand'");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Distance> delta) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'movePositionDeltaCommand'");
    }

    @Override
    public Command holdCurrentPositionCommand() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'holdCurrentPositionCommand'");
    }

    @Override
    public Command resetPositionCommand() {
        return runOnce(() -> resetPosition()).withName("climber.resetPosition");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(() -> setVoltage(Volts.of(speed.get() * 12.0)), () -> setVoltage(Volts.of(0)))
                .withName("climber.setOverridenSpeed");
    }

    @Override
    public Command coastMotorsCommand() {
        return runEnd(() -> {
            motor.stopMotor();
            motor.setNeutralMode(NeutralModeValue.Coast);
        }, () -> {
            motor.setNeutralMode(NeutralModeValue.Brake);

            goalPosition = getPosition();
        }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming).withName("intake.coastMotors");
    }
}
