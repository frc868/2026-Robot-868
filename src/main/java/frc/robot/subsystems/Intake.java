package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.Intake.Constants.*;

import java.util.function.Supplier;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DynamicMotionMagicVoltage;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.EqualsUtil;
import com.techhounds.houndutil.houndlib.subsystems.BaseIntake;
import com.techhounds.houndutil.houndlib.subsystems.BaseLinearMechanism;
import com.techhounds.houndutil.houndlog.SignalManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

@LoggedObject
public class Intake extends SubsystemBase implements BaseIntake, BaseLinearMechanism<LINEAR.POSITION> {
    public static final class Constants {
        public static final class LINEAR {
            public static final int CAN_ID_LEFT = 16;
            public static final int CAN_ID_RIGHT = 17;
            public static final String CAN_BUS = "canivore";

            public static final Current CURRENT_LIMIT = Amps.of(40);

            public static final InvertedValue INVERSION = InvertedValue.CounterClockwise_Positive;

            public static final double GEAR_RATIO = 48.0 / 11.0;

            public static final DCMotor GEAR_BOX = DCMotor.getKrakenX44(2);

            public static final double kS = 0.1;
            public static final double kV = 2.0;
            public static final double kG = 0.0;
            public static final double kA = 0.2;
            public static final double kP = 8.0;
            public static final double kI = 0.0;
            public static final double kD = 0.0;

            public static final LinearVelocity MAX_VELOCITY = MetersPerSecond.of(0.5);
            public static final LinearAcceleration MAX_ACCELERATION = MetersPerSecondPerSecond.of(0.5);
            public static final Distance TOLERANCE = Meters.of(0.01);

            public static final Distance PINION_PITCH_DIAMETER = Inches.of(.9);
            public static final Distance PINION_PITCH_CIRCUMFERENCE = PINION_PITCH_DIAMETER.times(Math.PI);

            public static final Angle RACK_ANGLE = Degrees.of(11.47);

            public static enum POSITION {
                EXTENDED(Inches.of(11.0 + (15.0 / 16.0))),
                ZERO(Meters.of(0.0)); // Fully retracted

                public final Distance value;

                private POSITION(Distance value) {
                    this.value = value;
                }
            }
        }

        public static final class ROLLER {
            public static final int CAN_ID_LEFT = 15;
            public static final int CAN_ID_RIGHT = 15;
            public static final String CAN_BUS = "rio";

            public static final Current CURRENT_LIMIT = Amps.of(30);

            public static final InvertedValue INVERSION = InvertedValue.Clockwise_Positive;

            public static final Voltage FORWARD_VOLTAGE = Volts.of(8.0);

            public static final Voltage REVERSE_VOLTAGE = Volts.of(-8.0);
        }

        // public static final double STALL_VELOCITY = 10;
    }

    @Log
    private final TalonFX leftRollerMotor;
    @Log
    private final TalonFX rightRollerMotor;
    @Log
    private final TalonFX leftLinearMotor;
    @Log
    private final TalonFX rightLinearMotor;

    // Goal position tracking
    private Distance goalPosition = Meters.of(0.0);

    private final DynamicMotionMagicVoltage positionRequest = new DynamicMotionMagicVoltage(Radians.zero(),
            RotationsPerSecond
                    .of(LINEAR.MAX_VELOCITY.in(MetersPerSecond) / LINEAR.PINION_PITCH_CIRCUMFERENCE.in(Meters)),
            RotationsPerSecondPerSecond.of(
                    LINEAR.MAX_ACCELERATION.in(MetersPerSecondPerSecond)
                            / LINEAR.PINION_PITCH_CIRCUMFERENCE.in(Meters)))
            .withEnableFOC(true).withUseTimesync(true);

    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true).withUseTimesync(true);

    /** A signal containing the angle of the intake pinion */
    private final StatusSignal<Angle> positionLinearSignal;
    /** A signal containing the velocity of the intake pinion */
    private final StatusSignal<AngularVelocity> velocityLinearSignal;
    /** A signal containing the acceleration of the intake pinion */
    private final StatusSignal<AngularAcceleration> accelerationLinearSignal;
    /** A signal containing the applied voltage of the intake pinion */
    private final StatusSignal<Voltage> voltageLinearSignal;
    /** A signal containing the applied voltage of the intake roller */
    private final StatusSignal<Voltage> voltageRollerSignal;

    public Intake() {
        leftRollerMotor = new TalonFX(ROLLER.CAN_ID_LEFT, ROLLER.CAN_BUS);
        rightRollerMotor = new TalonFX(ROLLER.CAN_ID_RIGHT, ROLLER.CAN_BUS);

        TalonFXConfiguration rollerMotorsConfig = new TalonFXConfiguration();

        if (RobotBase.isReal()) {
            rollerMotorsConfig.CurrentLimits.withStatorCurrentLimit(ROLLER.CURRENT_LIMIT)
                    .withStatorCurrentLimitEnable(true);
        }

        rollerMotorsConfig.MotorOutput.withInverted(ROLLER.INVERSION);
        rollerMotorsConfig.MotorOutput.withNeutralMode(NeutralModeValue.Brake);

        leftRollerMotor.getConfigurator().apply(rollerMotorsConfig);
        rightRollerMotor.getConfigurator().apply(rollerMotorsConfig);

        rightRollerMotor.setControl(new Follower(ROLLER.CAN_ID_LEFT, MotorAlignmentValue.Opposed));

        voltageRollerSignal = leftRollerMotor.getMotorVoltage();

        leftLinearMotor = new TalonFX(LINEAR.CAN_ID_LEFT, LINEAR.CAN_BUS);
        rightLinearMotor = new TalonFX(LINEAR.CAN_ID_LEFT, LINEAR.CAN_BUS);

        TalonFXConfiguration linearMotorsConfig = new TalonFXConfiguration();

        linearMotorsConfig.Slot0.withKP(LINEAR.kP).withKI(LINEAR.kI).withKD(LINEAR.kD).withKG(LINEAR.kG)
                .withKS(LINEAR.kS)
                .withKV(LINEAR.kV).withKA(LINEAR.kA);

        if (RobotBase.isReal()) {
            linearMotorsConfig.CurrentLimits.withStatorCurrentLimit(LINEAR.CURRENT_LIMIT)
                    .withStatorCurrentLimitEnable(true);
        }

        linearMotorsConfig.MotorOutput.withInverted(LINEAR.INVERSION);
        linearMotorsConfig.MotorOutput.withNeutralMode(NeutralModeValue.Brake);

        leftLinearMotor.getConfigurator().apply(linearMotorsConfig);
        rightLinearMotor.getConfigurator().apply(linearMotorsConfig);

        rightLinearMotor.setControl(new Follower(LINEAR.CAN_ID_LEFT, MotorAlignmentValue.Opposed));

        positionLinearSignal = leftLinearMotor.getPosition();
        velocityLinearSignal = leftLinearMotor.getVelocity();
        accelerationLinearSignal = leftLinearMotor.getAcceleration();
        voltageLinearSignal = leftLinearMotor.getMotorVoltage();

        SignalManager.register(LINEAR.CAN_BUS, positionLinearSignal, velocityLinearSignal, accelerationLinearSignal,
                voltageLinearSignal, voltageRollerSignal);
    }

    @Override
    public Distance getPosition() {
        return Meters.of(positionLinearSignal.getValue().in(Rotations) * LINEAR.PINION_PITCH_CIRCUMFERENCE.in(Meters) * Math.cos(LINEAR.RACK_ANGLE.in(Radians)));
    }

    @Override
    public void resetPosition() {
        leftLinearMotor.setPosition(Rotations.of(LINEAR.POSITION.ZERO.value.in(Meters) / LINEAR.PINION_PITCH_CIRCUMFERENCE.in(Meters) / Math.cos(LINEAR.RACK_ANGLE.in(Radians))));
    }

    @Override
    public void setVoltage(Voltage voltage) {
        leftLinearMotor.setControl(voltageRequest.withOutput(MathUtil.clamp(voltage.in(Volts), -12, 12)));
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        return runOnce(() -> {
            leftLinearMotor.setControl(positionRequest.withPosition(goalPosition.in(Meters) / LINEAR.PINION_PITCH_CIRCUMFERENCE.in(Meters) / Math.cos(LINEAR.RACK_ANGLE.in(Radians))));
        });
    }

    @Override
    public Command moveToPositionCommand(Supplier<LINEAR.POSITION> goalPositionSupplier) {
        return runOnce(() -> {
            goalPosition = goalPositionSupplier.get().value;
        }).andThen(moveToCurrentGoalCommand()).until(this::atGoal).withName("intake.moveToPosition");
    }

    // public boolean stallChecker() {
    // return (((leftMotor.getStatorCurrent()).getValueAsDouble() >
    // (Constants.LEFT_CURRENT_LIMIT.in(Amps)))
    // && ((leftMotor.getVelocity()).getValueAsDouble()) <
    // Constants.STALL_VELOCITY);
    // }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Distance> goalPositionSupplier) {
        return runOnce(() -> {
            goalPosition = goalPositionSupplier.get();
        }).andThen(moveToCurrentGoalCommand()).until(this::atGoal).withName("intake.moveToArbitraryPosition");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Distance> delta) {
        return runOnce(() -> {
            goalPosition = goalPosition.plus(delta.get());
        }).andThen(moveToCurrentGoalCommand()).until(this::atGoal).withName("intake.moveToPositionDelta");
    }

    @Override
    public Command holdCurrentPositionCommand() {
        return runOnce(() -> {
            goalPosition = getPosition();
        }).andThen(moveToCurrentGoalCommand()).withName("intake.holdCurrentPosition");
    }

    @Override
    public Command resetPositionCommand() {
        return runOnce(() -> {
            resetPosition();
        }).withName("intake.resetPosition");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(() -> setVoltage(Volts.of(speed.get() * 12.0)), () -> setVoltage(Volts.of(0)))
                .withName("intake.setOverridenSpeed");
    }

    @Override
    public Command coastMotorsCommand() {
        return runEnd(() -> {
            leftLinearMotor.stopMotor();
            rightLinearMotor.stopMotor();
            leftLinearMotor.setNeutralMode(NeutralModeValue.Coast);
            rightLinearMotor.setNeutralMode(NeutralModeValue.Coast);
        }, () -> {
            leftLinearMotor.setNeutralMode(NeutralModeValue.Brake);
            rightLinearMotor.setNeutralMode(NeutralModeValue.Brake);

            goalPosition = getPosition();
        }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming).withName("turret.coastMotors");
    }

    @Override
    public Command runRollersCommand() {
        return run(() -> {
            leftRollerMotor.setControl(voltageRequest.withOutput(ROLLER.FORWARD_VOLTAGE));
        });
    }

    @Override
    public Command reverseRollersCommand() {
        return run(() -> {
            leftRollerMotor.setControl(voltageRequest.withOutput(ROLLER.REVERSE_VOLTAGE));
        });
    }

    @Override
    public Command stopRollersCommand() {
        return run(() -> leftRollerMotor.stopMotor());
    }

    /**
     * A method to return whether the intake is at its target position
     * 
     * @return true if yes, false otherwise
     */
    @Log
    public boolean atGoal() {
        return EqualsUtil.epsilonEquals(getPosition(), goalPosition, LINEAR.TOLERANCE);
    }
}