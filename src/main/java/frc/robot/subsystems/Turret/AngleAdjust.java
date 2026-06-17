package frc.robot.subsystems.Turret;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.Turret.AngleAdjust.Constants.*;

import java.util.function.Supplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.subsystems.BasePivot;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import frc.robot.subsystems.Turret.AngleAdjust.Constants.POSITION;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

// Subsystem for controlling turret pitch/hood angle adjust
@LoggedObject
public class AngleAdjust extends SubsystemBase implements BasePivot<POSITION> {

    // Subsystem hardware and tuning constants
    public static final class Constants {
        // Target encoder positions
        public enum POSITION {
            MINIMUM(Degrees.of(14.0)),
            MAXIMUM(Degrees.of(45.0)),
            STOWED(MINIMUM.value);

            public final Angle value;

            private POSITION(Angle value) {
                this.value = value;
            }
        }

        public static final int CAN_ID = 16;
        public static final Current CURRENT_LIMIT = Amps.of(40);
        public static final String CAN_BUS = "canivore";
        public static final InvertedValue INVERTED = InvertedValue.CounterClockwise_Positive;
        public static final double GEAR_RATIO = 12.25;

        // Real robot PID constants
        public static final double ADJUST_kP = 0.0;
        public static final double ADJUST_kI = 0.0;
        public static final double ADJUST_kD = 0.0;
        public static final double ADJUST_kA = 0.0;
        public static final double ADJUST_kS = 0.0;
        public static final double ADJUST_kV = 0.0;

        // Simulation PID constants
        public static final double ADJUST_SIM_kP = 2500.0;
        public static final double ADJUST_SIM_kD = 100.0;
        public static final double ADJUST_SIM_kG = 4.0;

        // Simulation physics variables
        public static final DCMotor ADJUST_MOTOR = DCMotor.getKrakenX60(1);
        public static final Angle TOLERANCE = Degrees.of(3.0);
        public static final AngularVelocity MAX_VELOCITY = RotationsPerSecond.of(5.0);
        public static final AngularAcceleration MAX_ACCELERATION = RotationsPerSecondPerSecond.of(10.0);
        public static final Distance ARM_LENGTH = Meters.of(0.2);
        public static final Mass MASS = Kilograms.of(0.907185);
        public static final MomentOfInertia MOI = KilogramSquareMeters
                .of(SingleJointedArmSim.estimateMOI(ARM_LENGTH.in(Meters), MASS.in(Kilograms)));
    }

    @Log
    private TalonFX adjustMotor;
    private MotionMagicTorqueCurrentFOC adjustControl = new MotionMagicTorqueCurrentFOC(POSITION.MINIMUM.value);

    // Simulation tool for physics modeling
    private SingleJointedArmSim adjustSim = new SingleJointedArmSim(
            ADJUST_MOTOR, GEAR_RATIO, MOI.in(KilogramSquareMeters), ARM_LENGTH.in(Meters),
            POSITION.MINIMUM.value.in(Radians), POSITION.MAXIMUM.value.in(Radians), true,
            POSITION.STOWED.value.in(Radians));

    @Log
    private Angle goalAngle = POSITION.STOWED.value;

    // Configures hardware and control profiles
    public AngleAdjust() {
        adjustMotor = new TalonFX(CAN_ID, CAN_BUS);
        adjustControl = new MotionMagicTorqueCurrentFOC(POSITION.MINIMUM.value);

        TalonFXConfiguration adjustConfig = new TalonFXConfiguration();
        adjustConfig.MotorOutput.withNeutralMode(NeutralModeValue.Brake);

        // Separate real robot current limits from simulation setup
        if (RobotBase.isReal()) {
            adjustConfig.CurrentLimits.withSupplyCurrentLimit(CURRENT_LIMIT);
            adjustConfig.CurrentLimits.withSupplyCurrentLimitEnable(true);
        } else {
            adjustControl.withSlot(1);
        }

        // Apply real robot slot gains
        adjustConfig.Slot0
                .withKP(ADJUST_kP)
                .withKI(ADJUST_kI)
                .withKD(ADJUST_kD)
                .withKA(ADJUST_kA)
                .withKS(ADJUST_kS)
                .withKV(ADJUST_kV)
                .withGravityType(GravityTypeValue.Arm_Cosine);

        // Apply simulation slot gains
        adjustConfig.Slot1
                .withKP(ADJUST_SIM_kP)
                .withKD(ADJUST_SIM_kD)
                .withKG(ADJUST_SIM_kG)
                .withGravityType(GravityTypeValue.Arm_Cosine);

        // Apply Motion Magic limits
        adjustConfig.MotionMagic
                .withMotionMagicCruiseVelocity(MAX_VELOCITY.in(RotationsPerSecond))
                .withMotionMagicAcceleration(MAX_ACCELERATION.in(RotationsPerSecondPerSecond));

        // Configure gear ratio and motor direction
        adjustConfig.Feedback.withSensorToMechanismRatio(GEAR_RATIO);
        adjustConfig.MotorOutput.withInverted(INVERTED);
        adjustMotor.getConfigurator().apply(adjustConfig);

        // Startup at stowed
        adjustMotor.setPosition(POSITION.STOWED.value);
    }

    // Returns true if the motor is within the allowed target tolerance
    @Log
    public boolean atGoal() {
        return getPosition().isNear(goalAngle, TOLERANCE);
    }

    // Returns the absolute physical angle measurement
    @Override
    public Angle getPosition() {
        return adjustMotor.getPosition().getValue();
    }

    // Seeds encoder position coordinates to matches the stowed value
    @Override
    public void resetPosition() {
        adjustMotor.setPosition(POSITION.STOWED.value);
    }

    // Controls motor with raw voltage values
    @Override
    public void setVoltage(Voltage voltage) {
        adjustMotor.setControl(new VoltageOut(voltage));
    }

    // Runs a continuous loop to drive the motor to the active goalAngle value
    @Override
    public Command moveToCurrentGoalCommand() {
        return run(() -> {
            adjustMotor.setControl(adjustControl.withPosition(goalAngle));
        }).withName("Moving to current goal");
    }

    // Sets the destination target to a predefined POSITION position state
    @Override
    public Command moveToPositionCommand(Supplier<POSITION> goalPositionSupplier) {
        return run(() -> goalAngle = goalPositionSupplier.get().value).andThen(
                moveToCurrentGoalCommand().until(this::atGoal))
                .withName("Moving to position " + goalPositionSupplier.get().name());
    }

    // Updates the target setting to any arbitrary calculated angle coordinate
    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Angle> goalPositionSupplier) {
        return runOnce(() -> goalAngle = goalPositionSupplier.get())
                .andThen(moveToCurrentGoalCommand().until(this::atGoal))
                .withName("Moving to arbitrary position " + goalAngle.in(Degrees) + " degrees");
    }

    // Shifts the current target value forward or backward by an angle
    @Override
    public Command movePositionDeltaCommand(Supplier<Angle> deltaSupplier) {
        return runOnce(() -> goalAngle = goalAngle.plus(deltaSupplier.get()))
                .andThen(moveToCurrentGoalCommand().until(this::atGoal))
                .withName("Moving  " + deltaSupplier.get().in(Degrees) + " degrees from current position");
    }

    // Locks the position into place by targeting current position
    @Override
    public Command holdCurrentPositionCommand() {
        return runOnce(() -> goalAngle = getPosition()).andThen(moveToCurrentGoalCommand())
                .withInterruptBehavior(InterruptionBehavior.kCancelSelf).withName("Holding current position");
    }

    // Resets encoder tracking back to the home
    @Override
    public Command resetPositionCommand() {
        return runOnce(this::resetPosition).withName("Resetting position");
    }

    // Converts a percent output speed parameter into active motor voltages
    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return run(() -> setVoltage(Volts.of(speed.get() * 12))).withName("Setting overridden speed");
    }

    // Removes brake to allow free manual movement
    @Override
    public Command coastMotorsCommand() {
        return startEnd(() -> {
            adjustMotor.stopMotor();
            adjustMotor.setNeutralMode(NeutralModeValue.Coast);
        }, () -> {
            adjustMotor.setNeutralMode(NeutralModeValue.Brake);
            goalAngle = getPosition();
        }).withName("Coasting motors");
    }

    // Handles physics calculations and simulated encoder telemetry
    @Override
    public void simulationPeriodic() {
        adjustSim.setInput(adjustMotor.getSimState().getMotorVoltage());
        adjustSim.update(0.02);

        adjustMotor.getSimState().setRawRotorPosition(adjustSim.getAngleRads() / (Math.PI * 2) * GEAR_RATIO);
        adjustMotor.getSimState().setRotorVelocity(adjustSim.getVelocityRadPerSec() / (Math.PI * 2) * GEAR_RATIO);
    }
}