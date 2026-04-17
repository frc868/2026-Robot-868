package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.Climber.Constants.*;

import java.util.function.Supplier;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DynamicMotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.Utils;
import com.techhounds.houndutil.houndlib.subsystems.BaseLinearMechanism;
import com.techhounds.houndutil.houndlog.SignalManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.subsystems.Climber.Constants.POSITION;

/** The T1 climber of the robot */
@LoggedObject
public class Climber extends SubsystemBase implements BaseLinearMechanism<POSITION> {
    /** The unchanging variables of this mechanism */
    public static final class Constants {
        /** The vertical set positions the climber */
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
        public static final int CAN_ID = 64;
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

        /** The acceptable linear distance from the goal position */
        public static final Distance TOLERANCE = Inches.of(.5);
        /** The linear cruise velocity for motion profiling */
        public static final LinearVelocity MAX_VELOCITY = FeetPerSecond.of(1.5);
        /** The linear acceleration for motion profiling */
        public static final LinearAcceleration MAX_ACCELERATION = FeetPerSecondPerSecond.of(3.0);

        /** The diameter of the string spool */
        public static final Distance DRUM_DIAMETER = Inches.of(1.75);
        /** The circumference of the string spool */
        public static final Distance DRUM_CIRCUMFERENCE = DRUM_DIAMETER.times(Math.PI);
    }

    /** The motor that drives the climber */
    @Log
    private final TalonFX motor;

    /** The position for the climber to target */
    @Log
    private Distance goalPosition = POSITION.ZERO.value;

    /** The controller to request a position */
    private final DynamicMotionMagicVoltage positionRequest = new DynamicMotionMagicVoltage(
            Rotations.of(goalPosition.in(Meters) / DRUM_CIRCUMFERENCE.in(Meters)),
            RotationsPerSecond.of(MAX_VELOCITY.in(MetersPerSecond) / DRUM_CIRCUMFERENCE.in(Meters)),
            RotationsPerSecondPerSecond
                    .of(MAX_ACCELERATION.in(MetersPerSecondPerSecond) / DRUM_CIRCUMFERENCE.in(Meters)))
            .withEnableFOC(true).withUseTimesync(true);
    /** The controller to set a voltage */
    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true).withUseTimesync(true);

    /** A signal containing the angle of the spool */
    private final StatusSignal<Angle> positionSignal;
    /** A signal containing the velocity of the spool */
    private final StatusSignal<AngularVelocity> velocitySignal;
    /** A signal containing the acceleration of the spool */
    private final StatusSignal<AngularAcceleration> accelerationSignal;
    /** A signal containing the applied voltage of the motor */
    private final StatusSignal<Voltage> voltageSignal;

    /** Whether the subsystem has been zeroed. Always true in sim */
    private boolean initialized = RobotBase.isSimulation();

    /** Intialize the climber */
    public Climber() {
        motor = new TalonFX(CAN_ID, CAN_BUS);
        TalonFXConfiguration motorConfig = new TalonFXConfiguration();

        if (RobotBase.isReal()) {
            motorConfig.CurrentLimits
                    .withStatorCurrentLimit(CURRENT_LIMIT)
                    .withStatorCurrentLimitEnable(true);
        }
        motorConfig.Feedback.withSensorToMechanismRatio(GEAR_RATIO);
        motorConfig.MotorOutput
                .withInverted(INVERSION)
                .withNeutralMode(NeutralModeValue.Brake);

        motor.getConfigurator().apply(motorConfig);

        positionSignal = motor.getPosition();
        velocitySignal = motor.getVelocity();
        accelerationSignal = motor.getAcceleration();
        voltageSignal = motor.getMotorVoltage();

        SignalManager.register(CAN_BUS, positionSignal, velocitySignal, accelerationSignal, voltageSignal);

        new Trigger(DriverStation::isEnabled).onTrue(Commands.runOnce(() -> goalPosition = getPosition()));
    }

    @Override
    public Distance getPosition() {
        return Meters.of(positionSignal.getValue().in(Rotations) * DRUM_CIRCUMFERENCE.in(Meters));
    }

    @Override
    public void resetPosition() {
        motor.setPosition(POSITION.ZERO.value.in(Meters) / DRUM_CIRCUMFERENCE.in(Meters));

        initialized = true;
    }

    @Override
    public void setVoltage(Voltage voltage) {
        motor.setControl(
                voltageRequest.withOutput(Utils.applySoftStops(Volts.of(MathUtil.clamp(voltage.in(Volts), -12.0, 12.0)),
                        getPosition(), POSITION.MIN.value, POSITION.MAX.value)));
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        return run(() -> {
            motor.setControl(positionRequest
                    .withPosition(Utils.applySoftStops(goalPosition, POSITION.MIN.value, POSITION.MAX.value).in(Meters)
                            / DRUM_CIRCUMFERENCE.in(Meters)));
        }).withName("climber.moveToCurrentGoal");
    }

    @Override
    public Command moveToPositionCommand(Supplier<POSITION> goalPositionSupplier) {
        return Commands.runOnce(() -> {
            goalPosition = goalPositionSupplier.get().value;
        }).andThen(moveToCurrentGoalCommand()).until(this::atGoal).withName("climber.moveToPosition");
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Distance> goalPositionSupplier) {
        return Commands.runOnce(() -> {
            goalPosition = goalPositionSupplier.get();
        }).andThen(moveToCurrentGoalCommand()).until(this::atGoal).withName("climber.moveToArbitraryPosition");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Distance> delta) {
        return Commands.runOnce(() -> {
            goalPosition = goalPosition.plus(delta.get());
        }).andThen(moveToCurrentGoalCommand()).until(this::atGoal).withName("climber.moveToPositionDelta");
    }

    @Override
    public Command holdCurrentPositionCommand() {
        return Commands.runOnce(() -> {
            goalPosition = getPosition();
        }).andThen(moveToCurrentGoalCommand()).withName("climber.holdCurrentPosition");
    }

    @Override
    public Command resetPositionCommand() {
        return runOnce(() -> resetPosition()).withName("climber.resetPosition");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(
                () -> setVoltage(Volts.of(speed.get() * 12.0)),
                () -> setVoltage(Volts.zero()))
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

    /**
     * A method to return whether the climber has been zeroed
     * 
     * @return true if yes, false otherwise
     */
    public boolean getInitialized() {
        return initialized;
    }

    /**
     * A method to return whether the climber is at its target position
     * 
     * @return true if yes, false otherwise
     */
    @Log
    public boolean atGoal() {
        return getPosition().isNear(goalPosition, TOLERANCE);
    }
}