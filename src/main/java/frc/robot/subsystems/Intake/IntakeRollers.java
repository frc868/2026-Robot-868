package frc.robot.subsystems.Intake;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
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
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.MomentOfInertia;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.Intake.IntakeRollers.Constants.*;

@LoggedObject
public class IntakeRollers extends SubsystemBase implements BaseIntake {
    // Constants for the intake rollers subsystem
    public static final class Constants {
        // CAN IDs for the intake roller motors
        public static final int INTAKE_LEFT_ID = 9;
        public static final int INTAKE_RIGHT_ID = 8;

        // Current Limits for the intake roller motors
        public static final Current INTAKE_CURRENT_LIMIT_SUPPLY = Amps.of(40);

        // Intake Canbus name
        public static final String INTAKE_CANBUS = "rio";

        // Intake inversions
        public static final InvertedValue INTAKE_RIGHT_INVERTED = InvertedValue.CounterClockwise_Positive;

        // Intake sensor to mechanism ratio (encoder counts to roller rotation)
        public static final double INTAKE_SENSOR_TO_MECHANISM_RATIO = 1.5;

        // Intake gains
        public static final double KP = 0.0;
        public static final double KS = 0.00;
        public static final double KV = 0.0;
        public static final double KA = 0.0;
        public static final double SIMKP = 40.0;

        // Intake system characteristics for simulation
        public static final DCMotor INTAKE_MOTOR = DCMotor.getKrakenX60Foc(2);
        public static final MomentOfInertia INTAKE_MOI = KilogramSquareMeters.of(0.01);

        // Intake goal velocities
        public static final AngularVelocity INTAKE_VELOCITY = RotationsPerSecond.of(50);
        public static final AngularVelocity OUTAKE_VELOCITY = RotationsPerSecond.of(-50);
    }

    // Creates things to be later configured
    // Intake motors
    @Log
    private TalonFX intakeRight;
    @Log
    private TalonFX intakeLeft;
    // Intake control
    private VelocityTorqueCurrentFOC intakeControl = new VelocityTorqueCurrentFOC(RotationsPerSecond.zero());
    // Intake goal velocities
    @Log
    private AngularVelocity goalVelocity = RotationsPerSecond.zero();
    private FlywheelSim intakeSim = new FlywheelSim(
            LinearSystemId.createFlywheelSystem(INTAKE_MOTOR, INTAKE_MOI.in(KilogramSquareMeters),
                    INTAKE_SENSOR_TO_MECHANISM_RATIO),
            INTAKE_MOTOR,
            0.2);

    public IntakeRollers() {
        // Initializes intake motors
        intakeRight = new TalonFX(INTAKE_RIGHT_ID, INTAKE_CANBUS);
        intakeLeft = new TalonFX(INTAKE_LEFT_ID, INTAKE_CANBUS);

        // Creates and sets intake motor configurations
        TalonFXConfiguration intakeConfig = new TalonFXConfiguration();
        intakeConfig.MotorOutput.withNeutralMode(NeutralModeValue.Coast);
        // Only applies current limits if the robot is real, to avoid issues with
        // simulation
        if (RobotBase.isReal()) {
            intakeConfig.CurrentLimits.withSupplyCurrentLimit(INTAKE_CURRENT_LIMIT_SUPPLY);
            intakeConfig.CurrentLimits.withSupplyCurrentLimitEnable(true);
        }else{
            intakeControl.withSlot(1);
        }

        intakeConfig.Slot1.withKP(SIMKP);
        intakeConfig.Slot0
                .withKP(KP)
                .withKS(KS)
                .withKV(KV)
                .withKA(KA);
        intakeConfig.MotorOutput.withInverted(INTAKE_RIGHT_INVERTED);
        intakeConfig.Feedback.withSensorToMechanismRatio(INTAKE_SENSOR_TO_MECHANISM_RATIO);
        intakeRight.getConfigurator().apply(intakeConfig);
        intakeLeft.getConfigurator().apply(intakeConfig);
        // Sets left motor to follow right motor
        intakeLeft.setControl(new Follower(INTAKE_RIGHT_ID, MotorAlignmentValue.Opposed));


    }

    @Override
    public Command runRollersCommand() {
        return run(() -> intakeRight.setControl(intakeControl.withVelocity(INTAKE_VELOCITY))).withName("Intaking");
    }

    @Override
    public Command reverseRollersCommand() {
        return run(() -> intakeRight.setControl(intakeControl.withVelocity(OUTAKE_VELOCITY))).withName("Outtaking");
    }

    @Override
    public Command stopRollersCommand() {
        return run(() -> intakeRight.stopMotor()).withName("Stopping");
    }

    public Command coastRollersCommand() {
        return run(() -> intakeRight.stopMotor()).withName("Coasting");
    }

    @Override
    public void simulationPeriodic() {
        intakeSim.setInputVoltage(intakeRight.getSimState().getMotorVoltage());

        intakeSim.update(0.02);
        double angularVelocity = intakeSim.getAngularVelocityRPM() * INTAKE_SENSOR_TO_MECHANISM_RATIO / 60.0;
        intakeRight.getSimState().setRotorVelocity(angularVelocity);
        intakeLeft.getSimState().setRotorVelocity(angularVelocity);
    }

    @Override
    public void periodic() {
        goalVelocity = intakeControl.getVelocityMeasure();
    }
}
