package frc.robot.subsystems.intake;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.KilogramSquareMeters;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;
import static frc.robot.subsystems.intake.IntakeRollers.Constants.*;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.subsystems.BaseIntake;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.MomentOfInertia;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

@LoggedObject
public class IntakeRollers extends SubsystemBase implements BaseIntake {

    public static final class Constants {

        // CAN IDs for intake roller motors
        public static final int CAN_ID_RIGHT_ROLLER = 8;
        public static final int CAN_ID_LEFT_ROLLER = 9;

        // Supply current limit applied on real robot
        public static final Current CURRENT_LIMIT_INTAKE_ROLLERS = Amps.of(40);

        // CAN bus name
        public static final String INTAKE_ROLLER_CANBUS = "roboRIO";

        // Motor inversion so rollers spin in correct intake direction
        public static final InvertedValue INVERTED_RIGHT_ROLLER = InvertedValue.CounterClockwise_Positive;

        // Gear ratio between sensor and roller mechanism
        public static final double INTAKE_SENSOR_TO_MECHANISM_RATIO = 1.5;

        // PID + feedforward gains for velocity control
        public static final double INTAKE_kP = 0.30;
        public static final double INTAKE_kI = 0.0;
        public static final double INTAKE_kD = 0.0;
        public static final double INTAKE_kA = 0.0;
        public static final double INTAKE_kS = 0.05;
        public static final double INTAKE_kV = 0.180;

        // Motor model used for simulation
        public static final DCMotor INTAKE_MOTOR = DCMotor.getKrakenX60Foc(2);

        // Estimated moment of inertia for intake rollers
        public static final MomentOfInertia INTAKE_ROLLER_MOI = KilogramSquareMeters.of(0.0003025894 * 10);

        // Intake goal velocities for intaking and outtaking
        public static final AngularVelocity INTAKE_VELOCITY = RotationsPerSecond.of(50);
        public static final AngularVelocity OUTTAKE_VELOCITY = RotationsPerSecond.of(-50);
    }

    // Primary intake roller motor
    @Log
    private TalonFX rightRollerMotor;

    // Secondary roller motor following the primary
    @Log
    private TalonFX leftRollerMotor;

    // Velocity-based FOC control request
    private VelocityTorqueCurrentFOC intakeRollersControl = new VelocityTorqueCurrentFOC(RotationsPerSecond.zero());

    // Flywheel simulation used during robot simulation
    private AngularVelocity goalVelocity = RotationsPerSecond.zero();
    private FlywheelSim intakeRollerSim = new FlywheelSim(
            LinearSystemId.createFlywheelSystem(INTAKE_MOTOR, INTAKE_ROLLER_MOI.in(KilogramSquareMeters),
                    INTAKE_SENSOR_TO_MECHANISM_RATIO),
            INTAKE_MOTOR, 0.02);

    // Creates and configures the intake rollers subsystem
    public IntakeRollers() {

        // Initialize TalonFX motors on CANivore bus
        rightRollerMotor = new TalonFX(CAN_ID_RIGHT_ROLLER, INTAKE_ROLLER_CANBUS);
        leftRollerMotor = new TalonFX(CAN_ID_LEFT_ROLLER, INTAKE_ROLLER_CANBUS);

        // Base TalonFX configuration for both motors
        TalonFXConfiguration rollerConfig = new TalonFXConfiguration();

        // Enable Coast mode so rollers facilitate motion when idle
        rollerConfig.MotorOutput.withNeutralMode(NeutralModeValue.Coast);

        // Only apply current limits on real hardware to prevent simulation issues
        if (RobotBase.isReal()) {
            rollerConfig.CurrentLimits.withSupplyCurrentLimit(CURRENT_LIMIT_INTAKE_ROLLERS);
            rollerConfig.CurrentLimits.withSupplyCurrentLimitEnable(true);
        }
        // Configure motor inversion so rollers spin in correct direction for intake
        // when positive voltage is applied
        rollerConfig.MotorOutput.withInverted(INVERTED_RIGHT_ROLLER);

        // Configure velocity PID + feedforward gains
        rollerConfig.Slot0
                .withKP(INTAKE_kP)
                .withKI(INTAKE_kI)
                .withKD(INTAKE_kD)
                .withKA(INTAKE_kA)
                .withKS(INTAKE_kS)
                .withKV(INTAKE_kV);
        // Configure gear ratio
        rollerConfig.Feedback.withSensorToMechanismRatio(INTAKE_SENSOR_TO_MECHANISM_RATIO);

        // Apply configuration to both motors
        rightRollerMotor.getConfigurator().apply(rollerConfig);
        leftRollerMotor.getConfigurator().apply(rollerConfig);
        // Set left motor to follow right motor with opposed output so they spin in same
        // direction
        leftRollerMotor.setControl(new Follower(CAN_ID_RIGHT_ROLLER, MotorAlignmentValue.Opposed));

    }

    @Override
    public Command runRollersCommand() {
        // return run (()->rightRollerMotor.setControl(new
        // VoltageOut(12.0))).withName("Intaking at full voltage");
        return run(() -> rightRollerMotor.setControl(intakeRollersControl.withVelocity(INTAKE_VELOCITY)))
                .withName("Intaking");
    }

    @Override
    public Command reverseRollersCommand() {
        return run(() -> rightRollerMotor.setControl(intakeRollersControl.withVelocity(OUTTAKE_VELOCITY)))
                .withName("Outtaking");
    }

    @Override
    public Command stopRollersCommand() {
        return run(() -> rightRollerMotor.stopMotor()).withName("Stopping Intake Rollers");
    }

    public Command coastRollersCommand() {
        return run(() -> rightRollerMotor.setControl(new VoltageOut(0.0).withEnableFOC(true))).withName("Coasting");
    }

    @Override
    public void simulationPeriodic() {
        // Apply motor voltage to simulation model
        intakeRollerSim.setInput(rightRollerMotor.getSimState().getMotorVoltage());
        intakeRollerSim.update(0.02);
        double angularVelocity = intakeRollerSim.getAngularVelocity().times(INTAKE_SENSOR_TO_MECHANISM_RATIO)
                .in(RotationsPerSecond);
        double angularAcceleration = intakeRollerSim.getAngularAcceleration().times(INTAKE_SENSOR_TO_MECHANISM_RATIO)
                .in(RotationsPerSecondPerSecond);
        // Update simulated sensor velocity
        rightRollerMotor.getSimState().setRotorVelocity(angularVelocity);
        leftRollerMotor.getSimState().setRotorVelocity(angularVelocity);
        // Update simulated acceleration
        rightRollerMotor.getSimState().setRotorAcceleration(angularAcceleration);
        leftRollerMotor.getSimState().setRotorAcceleration(angularAcceleration);
    }

    public void periodic() {
        goalVelocity = intakeRollersControl.getVelocityMeasure();
    }
}
