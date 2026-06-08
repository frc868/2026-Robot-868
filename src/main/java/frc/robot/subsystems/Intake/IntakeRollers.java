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
        public static final int CAN_ID_RIGHT = 8;
        public static final int CAN_ID_LEFT = 9;

        // Supply current limit applied on real robot
        public static final Current CURRENT_LIMIT = Amps.of(40);

        // CAN bus name
        public static final String CAN_BUS = "roboRIO";

        // Motor inversion so rollers spin in correct intake direction
        public static final InvertedValue INVERTED_RIGHT_ROLLER = InvertedValue.CounterClockwise_Positive;

        // Gear ratio between sensor and roller mechanism
        public static final double GEAR_RATIO = 1.5;

        // PID + feedforward gains for velocity control
        public static final double INTAKE_kP = 0.0;
        public static final double INTAKE_kI = 0.0;
        public static final double INTAKE_kD = 0.0;
        public static final double INTAKE_kA = 0.0;
        public static final double INTAKE_kS = 0.0;
        public static final double INTAKE_kV = 0.0;
        public static final double INTAKE_SIM_kP = 0.0;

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
    private TalonFX rightMotor;

    // Secondary roller motor following the primary
    @Log
    private TalonFX leftMotor;
    // Velocity-based FOC control request
    private VelocityTorqueCurrentFOC intakeRollersControl = new VelocityTorqueCurrentFOC(RotationsPerSecond.zero());

    // Flywheel simulation used during robot simulation
    private AngularVelocity goalVelocity = RotationsPerSecond.zero();
    private FlywheelSim sim = new FlywheelSim(
            LinearSystemId.createFlywheelSystem(INTAKE_MOTOR, INTAKE_ROLLER_MOI.in(KilogramSquareMeters),
                   GEAR_RATIO),
            INTAKE_MOTOR, 0.02);

    // Creates and configures the intake rollers subsystem
    public IntakeRollers() {

        // Initialize TalonFX motors on CANivore bus
        rightMotor = new TalonFX(CAN_ID_RIGHT, CAN_BUS);
        leftMotor = new TalonFX(CAN_ID_LEFT, CAN_BUS);

        // Base TalonFX configuration for both motors
        TalonFXConfiguration rollerConfig = new TalonFXConfiguration();

        // Enable Coast mode so rollers facilitate motion when idle
        rollerConfig.MotorOutput.withNeutralMode(NeutralModeValue.Coast);

        // Only apply current limits on real hardware to prevent simulation issues
        if (RobotBase.isReal()) {
            rollerConfig.CurrentLimits.withSupplyCurrentLimit(CURRENT_LIMIT);
            rollerConfig.CurrentLimits.withSupplyCurrentLimitEnable(true);
        } else {
            intakeRollersControl.withSlot(1);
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
        rollerConfig.Slot1
                .withKP(INTAKE_SIM_kP);
        
        // Configure gear ratio
        rollerConfig.Feedback.withSensorToMechanismRatio(GEAR_RATIO);

        // Apply configuration to both motors
        rightMotor.getConfigurator().apply(rollerConfig);
        leftMotor.getConfigurator().apply(rollerConfig);
        // Set left motor to follow right motor with opposed output so they spin in same
        // direction
        leftMotor.setControl(new Follower(CAN_ID_RIGHT, MotorAlignmentValue.Opposed));

    }

    @Override
    public Command runRollersCommand() {
        // return run (()->rightRollerMotor.setControl(new
        // VoltageOut(12.0))).withName("Intaking at full voltage");
        return run(() -> rightMotor.setControl(intakeRollersControl.withVelocity(INTAKE_VELOCITY)))
                .withName("Intaking");
    }

    @Override
    public Command reverseRollersCommand() {
        return run(() -> rightMotor.setControl(intakeRollersControl.withVelocity(OUTTAKE_VELOCITY)))
                .withName("Outtaking");
    }

    @Override
    public Command stopRollersCommand() {
        return run(() -> rightMotor.stopMotor()).withName("Stopping Intake Rollers");
    }

    public Command coastRollersCommand() {
        return run(() -> rightMotor.setControl(new VoltageOut(0.0).withEnableFOC(true))).withName("Coasting");
    }

    @Override
    public void simulationPeriodic() {
        // Apply motor voltage to simulation model
        sim.setInput(rightMotor.getSimState().getMotorVoltage());
        sim.update(0.02);
        double angularVelocity = sim.getAngularVelocity().times(GEAR_RATIO)
                .in(RotationsPerSecond);
        double angularAcceleration = sim.getAngularAcceleration().times(GEAR_RATIO)
                .in(RotationsPerSecondPerSecond);
        // Update simulated sensor velocity
        rightMotor.getSimState().setRotorVelocity(angularVelocity);
        leftMotor.getSimState().setRotorVelocity(angularVelocity);
        // Update simulated acceleration
        rightMotor.getSimState().setRotorAcceleration(angularAcceleration);
        leftMotor.getSimState().setRotorAcceleration(angularAcceleration);
    }

    public void periodic() {
        goalVelocity = intakeRollersControl.getVelocityMeasure();
    }
}
