package frc.robot.subsystems.Intake;

import java.util.function.Supplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.subsystems.BaseLinearMechanism;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import frc.robot.subsystems.Intake.IntakeLinear.Constants.POSITIONS;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.Intake.IntakeLinear.Constants.*;
import static frc.robot.subsystems.Intake.IntakeRollers.Constants.INTAKE_SENSOR_TO_MECHANISM_RATIO;

@LoggedObject
public class IntakeLinear extends SubsystemBase implements BaseLinearMechanism<POSITIONS> {
    // Constants for intake linear subsystem
    public static final class Constants {
        public enum POSITIONS {
            RETRACTED(Inches.of(0.0)),
            EXTENDED(Inches.of(-12.0)),
            STOWED(Inches.of(-2.0));

            public final Distance position;

            private POSITIONS(Distance position) {
                this.position = position;
            }
        }

        // CAN IDs for intake linear motors
        public static final int LEFT_ID = 2;
        public static final int RIGHT_ID = 7;

        // Current limits for intake linear motors
        public static final Current CURRENT_LIMIT_SUPPLY = Amps.of(40);

        // Intake linear canbus name
        public static final String CANBUS = "canivore";

        // Intake linear inversions
        public static final InvertedValue RIGHT_INVERTED = InvertedValue.Clockwise_Positive;
        public static final InvertedValue LEFT_INVERTED = InvertedValue.CounterClockwise_Positive;

        // Intake linear sensor to mechanism ratio
        public static final double SENSOR_TO_MECHANISM_RATIO = 48.0 / 11.0;
        public static final double DISTANCE_PER_ROTATION = Math.PI * Math.cos(11.9089 * Math.PI / 180.0);

        // Intake linear gains
        public static final double KP = 2.0;
        public static final double KD = 0.0;
        public static final double KS = 0.0;
        public static final double KV = 0.07;
        public static final double KA = 0.001;
        public static final double KG = 0.229;

        // Intake linear max velo and accel
        public static final AngularVelocity MAX_VELOCITY = RotationsPerSecond.of(16);
        public static final AngularAcceleration MAX_ACCELERATION = RotationsPerSecondPerSecond.of(32);

        // Intake linear tolerance
        public static final Distance TOLERANCE = Inches.of(1);

        // Intake linear system characteristics for simulation
        public static final DCMotor GEARBOX = DCMotor.getKrakenX44(2);
        public static final Mass INTAKE_MASS = Pounds.of(10.0 * Math.sin(11.9089 * Math.PI / 180.0));

    }

    // Creates things to be later configured
    // Intake linear motors
    @Log
    private TalonFX leftLinear;
    @Log
    private TalonFX rightLinear;
    // Intake linear control
    // Motion Magic Torque Current FOC is used because it allows for smooth
    // trapezoidal motion profiling
    // and also uses torque current which is technically optimal for counteracting
    // forces using feedforward,
    // ex: because gravity applies a constant force, we want the kG to apply a
    // constant torque to counteract that force
    // because torque is porportional to current, current is the best option for
    // this control loop
    private MotionMagicTorqueCurrentFOC linearControl;
    // Intake linear goal position

    @Log
    private Distance goalPosition = Inches.zero();

    private ElevatorSim linearSim;

    public IntakeLinear() {
        // Initializes intake linear motors
        leftLinear = new TalonFX(Constants.LEFT_ID, Constants.CANBUS);
        rightLinear = new TalonFX(Constants.RIGHT_ID, Constants.CANBUS);
        // Configures intake linear motors
        TalonFXConfiguration linearConfig = new TalonFXConfiguration();
        linearConfig.MotorOutput.withNeutralMode(NeutralModeValue.Coast);
        linearConfig.Slot0
                .withKP(KP)
                .withKD(KD)
                .withKS(KS)
                .withKV(KV)
                .withKA(KA)
                .withKG(KG);
        linearConfig.MotionMagic
                .withMotionMagicCruiseVelocity(MAX_VELOCITY)
                .withMotionMagicAcceleration(MAX_ACCELERATION);
        if (RobotBase.isReal()) {
            linearConfig.CurrentLimits.withSupplyCurrentLimit(CURRENT_LIMIT_SUPPLY);
            linearConfig.CurrentLimits.withSupplyCurrentLimitEnable(true);
        }
        linearConfig.Feedback.withSensorToMechanismRatio(SENSOR_TO_MECHANISM_RATIO);
        linearConfig.MotorOutput.withInverted(LEFT_INVERTED);
        leftLinear.getConfigurator().apply(linearConfig);
        linearConfig.MotorOutput.withInverted(RIGHT_INVERTED);
        rightLinear.getConfigurator().apply(linearConfig);
        // Initializes intake linear control
        linearControl = new MotionMagicTorqueCurrentFOC(Radians.zero());

        // Initializes intake linear simulation
        linearSim = new ElevatorSim(GEARBOX, INTAKE_SENSOR_TO_MECHANISM_RATIO, INTAKE_MASS.in(Kilograms),
                Inches.of(1.0).in(Meters), POSITIONS.EXTENDED.position.in(Meters),
                POSITIONS.RETRACTED.position.in(Meters),
                true, POSITIONS.RETRACTED.position.in(Meters));
        rightLinear.setPosition(Rotations.of(0.0));
        leftLinear.setPosition(Rotations.of(0.0));
    }

    @Log
    @Override
    public Distance getPosition() {
        return Inches.of(leftLinear.getPosition().getValue().minus(rightLinear.getPosition().getValue()).in(Rotations)
                * DISTANCE_PER_ROTATION / 2.0);
    }

    @Log
    public boolean atGoal() {
        return getPosition().isNear(goalPosition, TOLERANCE);
    }

    @Override
    public void resetPosition() {
        rightLinear.setPosition(Rotations.zero());
        leftLinear.setPosition(Rotations.zero());
    }

    @Override
    public void setVoltage(Voltage voltage) {
        VoltageOut setVoltage = new VoltageOut(voltage);
        rightLinear.setControl(setVoltage);
        leftLinear.setControl(setVoltage);
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        return run(() -> {
            Angle goalAngle = Rotations.of(goalPosition.in(Inches) / DISTANCE_PER_ROTATION);
            rightLinear.setControl(linearControl.withPosition(goalAngle));
            leftLinear.setControl(linearControl.withPosition(goalAngle));
        }).withName("Moving to current goal");
    }

    @Override
    public Command moveToPositionCommand(Supplier<POSITIONS> goalPositionSupplier) {
        return Commands.runOnce(() -> goalPosition = goalPositionSupplier.get().position).andThen(
                moveToCurrentGoalCommand().until(this::atGoal))
                        .withName("Moving to position " + goalPositionSupplier.get().name());
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Distance> goalPositionSupplier) {
        return Commands.runOnce(() -> goalPosition = goalPositionSupplier.get()).andThen(
                moveToCurrentGoalCommand().until(this::atGoal))
                        .withName("Moving to arbitrary position " + goalPosition.in(Inches) + " inches");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Distance> delta) {
        return Commands.runOnce(() -> goalPosition = goalPosition.plus(delta.get())).andThen(
                moveToCurrentGoalCommand().until(this::atGoal))
                        .withName("Moving  " + delta.get().in(Inches) + " inches from current position");
    }

    @Override
    public Command holdCurrentPositionCommand() {
        return Commands.runOnce(() -> goalPosition = getPosition()).andThen(moveToCurrentGoalCommand())
                .withInterruptBehavior(InterruptionBehavior.kCancelSelf).withName("Holding current position");
    }

    @Override
    public Command resetPositionCommand() {
        return runOnce(() -> resetPosition()).withName("Resetting position");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return run(() -> setVoltage(Volts.of(speed.get() * 12.0)))
                .withName("Setting overridden speed to " + speed.get());
    }

    @Override
    public Command coastMotorsCommand() {
        return startEnd(() -> {
            leftLinear.stopMotor();
            rightLinear.stopMotor();
            leftLinear.setNeutralMode(NeutralModeValue.Coast);
            rightLinear.setNeutralMode(NeutralModeValue.Coast);
        }, () -> {
            leftLinear.setNeutralMode(NeutralModeValue.Brake);
            rightLinear.setNeutralMode(NeutralModeValue.Brake);
            goalPosition = getPosition();
        }).withName("Coasting motors");
    }

    @Override
    public void simulationPeriodic() {
        linearSim.setInput(leftLinear.getSimState().getMotorVoltage());
        linearSim.setInput(leftLinear.getSimState().getTorqueCurrent());
        linearSim.update(0.02);
        double position = Meters.of(linearSim.getPositionMeters()).in(Inches) / DISTANCE_PER_ROTATION;
        double velocity = MetersPerSecond.of(linearSim.getVelocityMetersPerSecond()).in(InchesPerSecond)
                / DISTANCE_PER_ROTATION;
        rightLinear.getSimState().setRawRotorPosition(position * SENSOR_TO_MECHANISM_RATIO);
        rightLinear.getSimState().setRotorVelocity(velocity * SENSOR_TO_MECHANISM_RATIO);
        leftLinear.getSimState().setRawRotorPosition(position * SENSOR_TO_MECHANISM_RATIO);
        leftLinear.getSimState().setRotorVelocity(velocity * SENSOR_TO_MECHANISM_RATIO);
    }

    @Override
    public void periodic() {
        SmartDashboard.putData(this);
    }

}
