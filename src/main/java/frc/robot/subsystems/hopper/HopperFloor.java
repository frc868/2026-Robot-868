package frc.robot.subsystems.hopper;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.hopper.HopperFloor.Constants.*;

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

public class HopperFloor extends SubsystemBase implements BaseIntake {
    public static final class Constants {
        // CAN IDs for the Floor motors
        public static final int CAN_ID_FLOOR = 1;

        // Supply current limit applied on real robot
        public static final Current CURRENT_LIMIT_FLOOR = Amps.of(40);

        // CAN bus name
        public static final String FLOOR_CANBUS = "canivore";

        // Motor inversion
        public static final InvertedValue FLOOR_RIGHT_INVERTED = InvertedValue.CounterClockwise_Positive;

        // Gear ratio between sensor and Floor mechanism
        public static final double FLOOR_SENSOR_TO_MECHANISM_RATIO = 12.0/7.0;

        // PID + feedforward gains for velocity control
        public static final double FLOOR_kP = 0.0;
        public static final double FLOOR_kI = 0.0;
        public static final double FLOOR_kD = 0.0;
        public static final double FLOOR_kS = 0.0;
        public static final double FLOOR_kV = 0.0;
        public static final double FLOOR_kA = 0.0;
        public static final double FLOOR_SIM_kP = 0.0;

        // Motor model used for simulation
        public static final DCMotor FLOOR_MOTOR = DCMotor.getKrakenX60Foc(1);
        // Estimated moment of inertia of the Floor mechanism
        public static final MomentOfInertia FLOOR_MOI = KilogramSquareMeters.of(0.00113);

        // Floor goal velocities for intaking and outtaking
        public static final AngularVelocity FEED_VELOCITY = RotationsPerSecond.of(25);
        public static final AngularVelocity OUTFEED_VELOCITY = RotationsPerSecond.of(-25);
    }

    // Primary Floor motor
    @Log
    private TalonFX FloorMotor;

    // Velocity-based FOC control request
    private VelocityTorqueCurrentFOC FloorControl;

    // Flywheel simulation used during robot simulation
    private AngularVelocity goalVelocity = RotationsPerSecond.zero();
    private FlywheelSim FloorSim;

    // Creates and configures the Floor subsystem
    public HopperFloor() {
        // Initialize Floor motor
        FloorMotor = new TalonFX(Constants.CAN_ID_FLOOR, Constants.FLOOR_CANBUS);

        // Configure motor
        TalonFXConfiguration FloorConfig = new TalonFXConfiguration();

        // Enable Coast mode so rollers facilitate motion when idle
        FloorConfig.MotorOutput.withNeutralMode(NeutralModeValue.Coast);

        // Only apply current limits on real hardware to prevent simulation issues
        if (RobotBase.isReal()) {
            FloorConfig.CurrentLimits.withSupplyCurrentLimit(Constants.CURRENT_LIMIT_FLOOR);
            FloorConfig.CurrentLimits.withSupplyCurrentLimitEnable(true);
        } else {
            FloorControl.withSlot(1);
        }
        // Configure velocity PID + feedforward gains
        FloorConfig.Slot0
                .withKP(Constants.FLOOR_kP)
                .withKI(Constants.FLOOR_kI)
                .withKD(Constants.FLOOR_kD)
                .withKS(Constants.FLOOR_kS)
                .withKV(Constants.FLOOR_kV)
                .withKA(Constants.FLOOR_kA);
        FloorConfig.Slot1
                .withKP(Constants.FLOOR_SIM_kP);

        // Configure gear ratio
        FloorConfig.Feedback.withSensorToMechanismRatio(Constants.FLOOR_SENSOR_TO_MECHANISM_RATIO);

        // Apply configuration to motor with inversion for correct intake direction when
        // positive voltage is applied
        FloorConfig.MotorOutput.withInverted(Constants.FLOOR_RIGHT_INVERTED);
        FloorMotor.getConfigurator().apply(FloorConfig);

        // Initialize velocity control request
        FloorControl = new VelocityTorqueCurrentFOC(RotationsPerSecond.zero());

        // Initialize flywheel simulation with same parameters as real mechanism for
        // accurate simulation behavior
        FloorSim = new FlywheelSim(
                LinearSystemId.createFlywheelSystem(Constants.FLOOR_MOTOR,
                        Constants.FLOOR_MOI.in(KilogramSquareMeters), Constants.FLOOR_SENSOR_TO_MECHANISM_RATIO),
                Constants.FLOOR_MOTOR, 0.2);
    }

    @Override
    public Command runRollersCommand() {
        // return run (()->rightRollerMotor.setControl(new
        // VoltageOut(12.0))).withName("Intaking at full voltage");
        return run(() -> FloorMotor.setControl(FloorControl.withVelocity(Constants.FEED_VELOCITY)))
                .withName("Intaking");
    }

    @Override
    public Command reverseRollersCommand() {
        return run(() -> FloorMotor.setControl(FloorControl.withVelocity(Constants.OUTFEED_VELOCITY)))
                .withName("Outtaking");
    }

    @Override
    public Command stopRollersCommand() {
        return run(() -> FloorMotor.stopMotor()).withName("Stopping Feeding");
    }

    public Command coastRollersCommand() {
        return run(() -> FloorMotor.setControl(new VoltageOut(0.0).withEnableFOC(true))).withName("Coasting");
    }

    @Override
    public void simulationPeriodic() {
        // Apply motor voltage to simulation model
        FloorSim.setInput(FloorMotor.getSimState().getMotorVoltage());
        FloorSim.update(0.02);
        double angularVelocity = FloorSim.getAngularVelocity().times(Constants.FLOOR_SENSOR_TO_MECHANISM_RATIO)
                .in(RotationsPerSecond);
        double angularAcceleration = FloorSim.getAngularAcceleration()
                .times(Constants.FLOOR_SENSOR_TO_MECHANISM_RATIO).in(RotationsPerSecondPerSecond);
        // Update simulated sensor velocity
        FloorMotor.getSimState().setRotorVelocity(angularVelocity);
        // Update simulated acceleration
        FloorMotor.getSimState().setRotorAcceleration(angularAcceleration);
    }

    public void periodic() {
        goalVelocity = FloorControl.getVelocityMeasure();
    }
}