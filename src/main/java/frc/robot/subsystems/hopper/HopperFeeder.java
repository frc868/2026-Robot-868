package frc.robot.subsystems.hopper;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.hopper.HopperFeeder.Constants.*;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.subsystems.BaseIntake;
import com.techhounds.houndutil.houndlog.annotations.Log;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.MomentOfInertia;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class HopperFeeder extends SubsystemBase implements BaseIntake {
    public static final class Constants {
        // CAN IDs for the feeder motors
        public static final int CAN_ID_FEEDER = 9;

        // Supply current limit applied on real robot
        public static final Current CURRENT_LIMIT_FEEDER = Amps.of(40);

        // CAN bus name
        public static final String FEEDER_CANBUS = "canivore";

        // Motor inversion
        public static final InvertedValue FEEDER_RIGHT_INVERTED = InvertedValue.CounterClockwise_Positive;

        // Gear ratio between sensor and feeder mechanism
        public static final double FEEDER_SENSOR_TO_MECHANISM_RATIO = 5.0;

        // PID + feedforward gains for velocity control
        public static final double FEEDER_kP = 0.0;
        public static final double FEEDER_kI = 0.0;
        public static final double FEEDER_kD = 0.0;
        public static final double FEEDER_kS = 0.0;
        public static final double FEEDER_kV = 0.0;
        public static final double FEEDER_kA = 0.0;
        public static final double FEEDER_SIM_kP = 0.0;

        // Motor model used for simulation
        public static final DCMotor FEEDER_MOTOR = DCMotor.getKrakenX60Foc(1);

        // Estimated moment of inertia of the feeder mechanism
        public static final MomentOfInertia FEEDER_MOI = KilogramSquareMeters.of(0.00113);

        // Feeder goal velocities for intaking and outtaking
        public static final AngularVelocity FEED_VELOCITY = RotationsPerSecond.of(15);
        public static final AngularVelocity OUTFEED_VELOCITY = RotationsPerSecond.of(-15);
    }

    // Primary feeder motor
    @Log
    private TalonFX feederMotor;

    // Velocity-based FOC control request
    private VelocityTorqueCurrentFOC feederControl;

    // Flywheel simulation used during robot simulation
    private AngularVelocity goalVelocity = RotationsPerSecond.zero();
    private FlywheelSim feederSim;

    // Creates and configures the feeder subsystem
    public HopperFeeder() {
        // Initialize feeder motor
        feederMotor = new TalonFX(Constants.CAN_ID_FEEDER, Constants.FEEDER_CANBUS);

        // Configure motor
        TalonFXConfiguration feederConfig = new TalonFXConfiguration();

        // Enable Coast mode so rollers facilitate motion when idle
        feederConfig.MotorOutput.withNeutralMode(NeutralModeValue.Coast);

        // Only apply current limits on real hardware to prevent simulation issues
        if (RobotBase.isReal()) {
            feederConfig.CurrentLimits.withSupplyCurrentLimit(Constants.CURRENT_LIMIT_FEEDER);
            feederConfig.CurrentLimits.withSupplyCurrentLimitEnable(true);
        } else {
            feederControl.withSlot(1);
        }
        // Configure velocity PID + feedforward gains
        feederConfig.Slot0
                .withKP(Constants.FEEDER_kP)
                .withKI(Constants.FEEDER_kI)
                .withKD(Constants.FEEDER_kD)
                .withKS(Constants.FEEDER_kS)
                .withKV(Constants.FEEDER_kV)
                .withKA(Constants.FEEDER_kA);
        feederConfig.Slot1
                .withKP(Constants.FEEDER_SIM_kP);

        // Configure gear ratio
        feederConfig.Feedback.withSensorToMechanismRatio(Constants.FEEDER_SENSOR_TO_MECHANISM_RATIO);

        // Apply configuration to motor with inversion for correct intake direction when
        // positive voltage is applied
        feederConfig.MotorOutput.withInverted(Constants.FEEDER_RIGHT_INVERTED);
        feederMotor.getConfigurator().apply(feederConfig);

        // Initialize velocity control request
        feederControl = new VelocityTorqueCurrentFOC(RotationsPerSecond.zero());

        // Initialize flywheel simulation with same parameters as real mechanism for
        // accurate simulation behavior
        feederSim = new FlywheelSim(
                LinearSystemId.createFlywheelSystem(Constants.FEEDER_MOTOR,
                        Constants.FEEDER_MOI.in(KilogramSquareMeters), Constants.FEEDER_SENSOR_TO_MECHANISM_RATIO),
                Constants.FEEDER_MOTOR, 0.2);
    }

    @Override
    public Command runRollersCommand() {
        // return run (()->rightRollerMotor.setControl(new
        // VoltageOut(12.0))).withName("Intaking at full voltage");
        return run(() -> feederMotor.setControl(feederControl.withVelocity(Constants.FEED_VELOCITY)))
                .withName("Intaking");
    }

    @Override
    public Command reverseRollersCommand() {
        return run(() -> feederMotor.setControl(feederControl.withVelocity(Constants.OUTFEED_VELOCITY)))
                .withName("Outtaking");
    }

    @Override
    public Command stopRollersCommand() {
        return run(() -> feederMotor.stopMotor()).withName("Stopping Feeding");
    }

    public Command coastRollersCommand() {
        return run(() -> feederMotor.setControl(new VoltageOut(0.0).withEnableFOC(true))).withName("Coasting");
    }

    @Override
    public void simulationPeriodic() {
        // Apply motor voltage to simulation model
        feederSim.setInput(feederMotor.getSimState().getMotorVoltage());
        feederSim.update(0.02);
        double angularVelocity = feederSim.getAngularVelocity().times(Constants.FEEDER_SENSOR_TO_MECHANISM_RATIO)
                .in(RotationsPerSecond);
        double angularAcceleration = feederSim.getAngularAcceleration()
                .times(Constants.FEEDER_SENSOR_TO_MECHANISM_RATIO).in(RotationsPerSecondPerSecond);
        // Update simulated sensor velocity
        feederMotor.getSimState().setRotorVelocity(angularVelocity);
        // Update simulated acceleration
        feederMotor.getSimState().setRotorAcceleration(angularAcceleration);
    }

    public void periodic() {
        goalVelocity = feederControl.getVelocityMeasure();
    }
}