package frc.robot.subsystems.turret;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.turret.Rotation.Constants.*;

import java.util.function.Supplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.subsystems.BasePivot;
import com.techhounds.houndutil.houndlog.annotations.Log;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.turret.Rotation.Constants.POSITION;

public class Rotation extends SubsystemBase implements BasePivot<POSITION> {
    public static final class Constants {
        public enum POSITION {
            MINIMUM(Degrees.of(-280.0)),
            MAXIMUM(Degrees.of(230.0)),
            STOWED(Degrees.of(0.0));

            public final Angle value;

            private POSITION(Angle value) {
                this.value = value;
            }
        }

        public static final int CAN_ID = 13;

        // Supply current limit applied on real robot
        public static final Current CURRENT_LIMIT = Amps.of(40);

        // CAN bus name
        public static final String CAN_BUS = "canivore";

        // Motor inversion so rollers spin in correct intake direction
        public static final InvertedValue INVERTED = InvertedValue.CounterClockwise_Positive;

        // Gear ratio between sensor and roller mechanism
        public static final double GEAR_RATIO = 54.0 / 1.0;

        // PID + feedforward gains for velocity control
        public static final double ROTATION_kP = 0.0;
        public static final double ROTATION_kI = 0.0;
        public static final double ROTATION_kD = 0.0;
        public static final double ROTATION_kA = 0.0;
        public static final double ROTATION_kS = 0.0;
        public static final double ROTATION_kV = 0.0;
        public static final double ROTATION_SIM_kP = 0.0;
        public static final double ROTATION_SIM_kD = 0.0;
        public static final double ROTATION_SIM_kA = 0.0;

        // Motor model used for simulation
        public static final DCMotor ROTATION_MOTOR = DCMotor.getKrakenX60Foc(1);

        public static final Angle TOLERANCE = Degrees.of(7.5);

        public static final AngularVelocity MAX_VELOCITY = RotationsPerSecond.of(2.66);
        public static final AngularAcceleration MAX_ACCELERATION = DegreesPerSecondPerSecond.of(Double.MAX_VALUE);

        public static final Distance ARM_LENGTH = Meters.of(0.15);
        public static final Mass MASS = Pounds.of(8.107);
        public static final MomentOfInertia MOI = KilogramSquareMeters
                .of(SingleJointedArmSim.estimateMOI(ARM_LENGTH.in(Meters), MASS.in(Kilograms)));
    }

    @Log
    private TalonFX rotationMotor;
    private MotionMagicTorqueCurrentFOC rotationControl;

    private SingleJointedArmSim rotationSim = new SingleJointedArmSim(
            ROTATION_MOTOR, GEAR_RATIO, MOI.in(KilogramSquareMeters), ARM_LENGTH.in(Meters),
            POSITION.MINIMUM.value.in(Radians), POSITION.MAXIMUM.value.in(Radians), false,
            POSITION.STOWED.value.in(Radians));

    @Log
    private Angle goalAngle = POSITION.STOWED.value;

    public Rotation() {
        rotationMotor = new TalonFX(CAN_ID, CAN_BUS);
        rotationControl = new MotionMagicTorqueCurrentFOC(POSITION.MINIMUM.value);
        TalonFXConfiguration rotationConfig = new TalonFXConfiguration();
        rotationConfig.MotorOutput.withNeutralMode(NeutralModeValue.Brake);

        if (RobotBase.isReal()) {
            rotationConfig.CurrentLimits.withSupplyCurrentLimit(CURRENT_LIMIT);
            rotationConfig.CurrentLimits.withSupplyCurrentLimitEnable(true);
        } else {
            rotationControl.withSlot(1);
        }

        rotationConfig.Slot0
                .withKP(ROTATION_kP)
                .withKI(ROTATION_kI)
                .withKD(ROTATION_kD)
                .withKA(ROTATION_kA)
                .withKS(ROTATION_kS)
                .withKV(ROTATION_kV);
        rotationConfig.Slot1
                .withKP(ROTATION_SIM_kP)
                .withKD(ROTATION_SIM_kD)
                .withKA(ROTATION_SIM_kA);

        rotationConfig.MotionMagic
                .withMotionMagicCruiseVelocity(MAX_VELOCITY.in(RotationsPerSecond))
                .withMotionMagicAcceleration(MAX_ACCELERATION.in(RotationsPerSecondPerSecond));

        rotationConfig.Feedback.withSensorToMechanismRatio(GEAR_RATIO);
        rotationConfig.MotorOutput.withInverted(INVERTED);
        rotationMotor.getConfigurator().apply(rotationConfig);

        rotationMotor.setPosition(POSITION.STOWED.value);

    }

    @Log
    public boolean atGoal() {
        return getPosition().isNear(goalAngle, TOLERANCE);
    }

    @Override
    public Angle getPosition() {
        return rotationMotor.getPosition().getValue();
    }

    @Override
    public void resetPosition() {
        rotationMotor.setPosition(POSITION.STOWED.value);
    }

    @Override
    public void setVoltage(Voltage voltage) {
        rotationMotor.setControl(new VoltageOut(voltage));
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        return run(() -> {
            rotationMotor.setControl(rotationControl.withPosition(goalAngle));
        }).withName("Moving to current goal");
    }

    @Override
    public Command moveToPositionCommand(Supplier<POSITION> goalPositionSupplier) {
        return run(() -> goalAngle = goalPositionSupplier.get().value).andThen(
                moveToCurrentGoalCommand().until(this::atGoal))
                .withName("Moving to position " + goalPositionSupplier.get().name());
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Angle> goalPositionSupplier) {
        return runOnce(() -> goalAngle = goalPositionSupplier.get())
                .andThen(moveToCurrentGoalCommand().until(this::atGoal))
                .withName("Moving to arbitrary position " + goalAngle.in(Degrees) + " degrees");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Angle> deltaSupplier) {
        return runOnce(() -> goalAngle = goalAngle.plus(deltaSupplier.get()))
                .andThen(moveToCurrentGoalCommand().until(this::atGoal))
                .withName("Moving  " + deltaSupplier.get().in(Degrees) + " degrees from current position");
    }

    @Override
    public Command holdCurrentPositionCommand() {
        return runOnce(() -> goalAngle = getPosition()).andThen(moveToCurrentGoalCommand())
                .withInterruptBehavior(InterruptionBehavior.kCancelSelf).withName("Holding current position");
    }

    @Override
    public Command resetPositionCommand() {
        return runOnce(() -> resetPosition()).withName("Resetting position");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return run(() -> setVoltage(Volts.of(speed.get() * 12))).withName("Setting overridden speed");
    }

    @Override
    public Command coastMotorsCommand() {
        return startEnd(() -> {
            rotationMotor.stopMotor();
            rotationMotor.setNeutralMode(NeutralModeValue.Coast);
        }, () -> {
            rotationMotor.setNeutralMode(NeutralModeValue.Brake);
            goalAngle = getPosition();
        }).withName("Coasting motors");
    }

    @Override
    public void simulationPeriodic() {
        rotationSim.setInput(rotationMotor.getSimState().getMotorVoltage());
        rotationSim.update(0.02);
        rotationMotor.getSimState().setRawRotorPosition(rotationSim.getAngleRads() / (Math.PI * 2) * GEAR_RATIO);
        rotationMotor.getSimState().setRotorVelocity(rotationSim.getVelocityRadPerSec() / (Math.PI * 2) * GEAR_RATIO);
    }

}
