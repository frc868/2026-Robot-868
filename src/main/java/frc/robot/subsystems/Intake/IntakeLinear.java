package frc.robot.subsystems.Intake;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.InchesPerSecond;
import static edu.wpi.first.units.Units.Kilograms;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Pounds;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.Intake.IntakeRollers.Constants.INTAKE_SENSOR_TO_MECHANISM_RATIO;

import java.util.function.Supplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.subsystems.BaseLinearMechanism;
import com.techhounds.houndutil.houndlog.annotations.Log;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Mass;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Intake.IntakeLinear.Constants.POSITIONS;

public class IntakeLinear extends SubsystemBase implements BaseLinearMechanism<POSITIONS> {
    public static final class Constants {
        public enum POSITIONS{
            RETRACTED(Inches.of(0.0)),
            EXTENDED(Inches.of(-12.0)),
            STOWED(Inches.of(-2.0));
            

            public final Distance position;
            private POSITIONS(Distance position){
                this.position = position;
            }

        }

        public static final int CAN_ID_RIGHT_EXTENSION = 7;
        public static final int CAN_ID_LEFT_EXTENSION = 2;

        public static final Current LINEAR_CURRENT_LIMIT_SUPPLY = Amps.of(50);

        public static final String INTAKE_LINEAR_CAN_BUS = "CANivore";

        public static final InvertedValue INTAKE_LINEAR_RIGHT_INVERTED = InvertedValue.Clockwise_Positive;
        public static final InvertedValue INTAKE_LINEAR_LEFT_INVERTED = InvertedValue.CounterClockwise_Positive;

        public static final double SENSOR_TO_MECHANISM_RATIO = 48.0/11.0;
        public static final double DISTANCE_PER_ROTATION = Math.PI * Math.cos(11.9089 * Math.PI / 180.0);

        // PID + feedforward gains for velocity control
        public static final double INTAKE_kP = 0.0;
        public static final double INTAKE_kI = 0.0;
        public static final double INTAKE_kD = 0.0;
        public static final double INTAKE_kA = 0.0;
        public static final double INTAKE_kS = 0.0;
        public static final double INTAKE_kV = 0.0;
        public static final double INTAKE_kG = 0.0;

        // Intake linear max velo and accel
        public static final AngularVelocity MAX_VELOCITY = RotationsPerSecond.of(16);
        public static final AngularAcceleration MAX_ACCELERATION = RotationsPerSecondPerSecond.of(32);

        // Intake linear tolerance
        public static final Distance TOLERANCE = Inches.of(0.25);

        // Intake linear system characteristics for simulation
        public static final DCMotor GEARBOX = DCMotor.getKrakenX44(2);
        public static final Mass INTAKE_MASS = Pounds.of(10.0 * Math.sin(11.9089 * Math.PI / 180.0));
    }
    
    @Log 
    private TalonFX rightExtension;
    @Log
    private TalonFX leftExtension;

    private MotionMagicTorqueCurrentFOC intakeLinearControl;

    @Log
    private Distance goalPosition = Inches.zero();

    @Log
    private Distance currentPosition = Inches.zero();

    private ElevatorSim linearSim;

    public IntakeLinear(){
        leftExtension = new TalonFX(Constants.CAN_ID_LEFT_EXTENSION, Constants.INTAKE_LINEAR_CAN_BUS);
        rightExtension = new TalonFX(Constants.CAN_ID_RIGHT_EXTENSION, Constants.INTAKE_LINEAR_CAN_BUS);
        TalonFXConfiguration linearConfig = new TalonFXConfiguration();
        linearConfig.MotorOutput.withNeutralMode(NeutralModeValue.Coast);
        linearConfig.Slot0  
                .withKP(Constants.INTAKE_kP)
                .withKI(Constants.INTAKE_kI)
                .withKD(Constants.INTAKE_kD)
                .withKS(Constants.INTAKE_kS)
                .withKV(Constants.INTAKE_kV)
                .withKA(Constants.INTAKE_kA)
                .withKG(Constants.INTAKE_kG);
        linearConfig.MotionMagic
            .withMotionMagicCruiseVelocity(Constants.MAX_VELOCITY)
            .withMotionMagicAcceleration(Constants.MAX_ACCELERATION);
        if (RobotBase.isReal()) {
            linearConfig.CurrentLimits.withSupplyCurrentLimit(Constants.LINEAR_CURRENT_LIMIT_SUPPLY);
            linearConfig.CurrentLimits.withSupplyCurrentLimitEnable(true);
        }
        linearConfig.Feedback.withSensorToMechanismRatio(Constants.SENSOR_TO_MECHANISM_RATIO);
        linearConfig.MotorOutput.withInverted(Constants.INTAKE_LINEAR_LEFT_INVERTED);
        leftExtension.getConfigurator().apply(linearConfig);
        linearConfig.MotorOutput.withInverted(Constants.INTAKE_LINEAR_RIGHT_INVERTED);
        rightExtension.getConfigurator().apply(linearConfig);
        intakeLinearControl = new MotionMagicTorqueCurrentFOC(Radians.zero());  
        linearSim = new ElevatorSim(Constants.GEARBOX, INTAKE_SENSOR_TO_MECHANISM_RATIO, Constants.INTAKE_MASS.in(Kilograms),
                Inches.of(1.0).in(Meters), POSITIONS.EXTENDED.position.in(Meters), POSITIONS.RETRACTED.position.in(Meters),
                true, POSITIONS.RETRACTED.position.in(Meters));
        rightExtension.setPosition(Rotations.of(0.0));
        leftExtension.setPosition(Rotations.of(0.0));
            
    }
    @Override
    public Distance getPosition() {
        return Inches.of(rightExtension.getPosition().getValue().plus(leftExtension.getPosition().getValue()).in(Rotations)
                * Constants.DISTANCE_PER_ROTATION / 2.0);
    }

    public boolean atGoal() {
        return getPosition().isNear(goalPosition, Constants.TOLERANCE);
    }

    @Override
    public void resetPosition() {
        rightExtension.setPosition(Rotations.zero());
        leftExtension.setPosition(Rotations.zero());
    }

    @Override
    public void setVoltage(Voltage voltage) {
        VoltageOut setVoltage = new VoltageOut(voltage);
        rightExtension.setControl(setVoltage);
        leftExtension.setControl(setVoltage);
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        return run(() -> {
            Angle goalAngle = Rotations.of(goalPosition.in(Inches)/Constants.DISTANCE_PER_ROTATION);
            rightExtension.setControl(intakeLinearControl.withPosition(goalAngle));
            leftExtension.setControl(intakeLinearControl.withPosition(goalAngle));
        }).withName("Moving to current goal");
    }

    @Override
    public Command moveToPositionCommand(Supplier<POSITIONS> goalPositionSupplier) {
        goalPosition = goalPositionSupplier.get().position;
        return moveToCurrentGoalCommand().until(this::atGoal)
                .withName("Moving to position " + goalPositionSupplier.get().name());
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Distance> goalPositionSupplier) {
        goalPosition = goalPositionSupplier.get();
        return moveToCurrentGoalCommand().until(this::atGoal)
                .withName("Moving to arbitrary position " + goalPosition.in(Inches) + " inches");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Distance> delta) {
        goalPosition = goalPosition.plus(delta.get());
        return moveToCurrentGoalCommand().until(this::atGoal)
                .withName("Moving  " + delta.get().in(Inches) + " inches from current position");
    }

    @Override
    public Command holdCurrentPositionCommand() {
        goalPosition = getPosition();
        throw new UnsupportedOperationException("Unimplemented method 'holdCurrentPositionCommand'");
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
        return run(() -> {
            leftExtension.stopMotor();
            rightExtension.stopMotor();
            leftExtension.setNeutralMode(NeutralModeValue.Coast);
            rightExtension.setNeutralMode(NeutralModeValue.Coast);
        }).withName("Coasting Motors");
    }
     @Override
    public void simulationPeriodic(){
        linearSim.setInput(leftExtension.getSimState().getMotorVoltage());
        linearSim.setInput(leftExtension.getSimState().getTorqueCurrent());
        linearSim.update(0.02);
        Angle position  = Rotations.of(Meters.of(linearSim.getPositionMeters()).in(Inches)/Constants.DISTANCE_PER_ROTATION);
        AngularVelocity velocity = RotationsPerSecond.of(MetersPerSecond.of(linearSim.getVelocityMetersPerSecond()).in(InchesPerSecond)/Constants.DISTANCE_PER_ROTATION);
        rightExtension.getSimState().setRawRotorPosition(position.times(Constants.SENSOR_TO_MECHANISM_RATIO));
        rightExtension.getSimState().setRotorVelocity(velocity.times(Constants.SENSOR_TO_MECHANISM_RATIO));
        leftExtension.getSimState().setRawRotorPosition(position.times(Constants.SENSOR_TO_MECHANISM_RATIO));
        leftExtension.getSimState().setRotorVelocity(velocity.times(Constants.SENSOR_TO_MECHANISM_RATIO));
    }
    @Override
    public void periodic() {
        currentPosition = getPosition();
        SmartDashboard.putData(this);
    }
}
