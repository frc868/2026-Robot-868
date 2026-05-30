package frc.robot.subsystems.turret;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.KilogramSquareMeters;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.turret.Flywheel.Constants.*;

import java.util.function.Supplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.subsystems.BaseFlywheel;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.MomentOfInertia;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

@LoggedObject
public class Flywheel extends SubsystemBase implements BaseFlywheel {

    public static final class Constants {

        // CAN IDs for flywheel motors
        public static final int CAN_ID_RIGHT = 17;
        public static final int CAN_ID_LEFT = 15;

        // Supply current limit applied on real robot
        public static final Current CURRENT_LIMIT = Amps.of(40);

        // Flywheel Canbus name
        public static final String CANBUS = "canivore";

        // Flywheel inversions
        public static final InvertedValue INVERTED_RIGHT_ROLLER = InvertedValue.CounterClockwise_Positive;

        // Gear ratio between sensor and roller mechanism
        public static final double GEAR_RATIO = 17.0/12.0;

        // PID + feedforward gains for velocity control
        public static final double FLYWHEEL_kP = 0.0;
        public static final double FLYWHEEL_kI = 0.0;
        public static final double FLYWHEEL_kD = 0.0;
        public static final double FLYWHEEL_kA = 0.0;
        public static final double FLYWHEEL_kS = 0.0;
        public static final double FLYWHEEL_kV = 0.0;
        public static final double FLYWHEEL_SIM_kP = 0.0;

        // Motor model used for simulation
        public static final DCMotor FLYWHEEL_MOTOR = DCMotor.getKrakenX60Foc(2);

        // Estimated moment of inertia for flywheel
        public static final MomentOfInertia FLYWHEEL_MOI = KilogramSquareMeters.of(0.03);

        // Flywheel goal velocities
        public static final AngularVelocity IDLE_VELOCITY = RotationsPerSecond.of(60);
    }

    // Primary flywheel motor
    @Log
    private TalonFX rightMotor;

    // Secondary flywheel motor following the primary
    @Log
    private TalonFX leftMotor;

    // Velocity-based FOC control request
    private VelocityTorqueCurrentFOC flywheelControl = new VelocityTorqueCurrentFOC(RotationsPerSecond.zero());

    // Flywheel simulation used during robot simulation
    private AngularVelocity goalVelocity = RotationsPerSecond.zero();
    private FlywheelSim sim = new FlywheelSim(
            LinearSystemId.createFlywheelSystem(FLYWHEEL_MOTOR, FLYWHEEL_MOI.in(KilogramSquareMeters),
                    GEAR_RATIO),
            FLYWHEEL_MOTOR, 0.02);

    // Creates and configures the FLYWHEEL rollers subsystem
    public Flywheel() {

        // Initialize TalonFX motors on CANivore bus
        rightMotor = new TalonFX(CAN_ID_RIGHT, CANBUS);
        leftMotor = new TalonFX(CAN_ID_LEFT, CANBUS);

        // Base TalonFX configuration for both motors
        TalonFXConfiguration flywheelConfig = new TalonFXConfiguration();

        // Enable Coast mode so flywheel facilitates motion when idle
        flywheelConfig.MotorOutput.withNeutralMode(NeutralModeValue.Coast);

        // Only apply current limits on real hardware to prevent simulation issues
        if (RobotBase.isReal()) {
            flywheelConfig.CurrentLimits.withSupplyCurrentLimit(CURRENT_LIMIT);
            flywheelConfig.CurrentLimits.withSupplyCurrentLimitEnable(true);
        } else {
            flywheelControl.withSlot(1);
        }
        // Configure motor inversion so rollers spin in correct direction for FLYWHEEL
        // when positive voltage is applied
        flywheelConfig.MotorOutput.withInverted(INVERTED_RIGHT_ROLLER);

        // Configure velocity PID + feedforward gains
        flywheelConfig.Slot0
                .withKP(FLYWHEEL_kP)
                .withKI(FLYWHEEL_kI)
                .withKD(FLYWHEEL_kD)
                .withKA(FLYWHEEL_kA)
                .withKS(FLYWHEEL_kS)
                .withKV(FLYWHEEL_kV);
        flywheelConfig.Slot1
                .withKP(FLYWHEEL_SIM_kP);
        
        // Configure gear ratio
        flywheelConfig.Feedback.withSensorToMechanismRatio(GEAR_RATIO);
        // Apply configuration to both motors
        rightMotor.getConfigurator().apply(flywheelConfig);
        leftMotor.getConfigurator().apply(flywheelConfig);
        // Set left motor to follow right motor with opposed output so they spin in same
        // direction
        leftMotor.setControl(new Follower(CAN_ID_RIGHT, MotorAlignmentValue.Opposed));

    }

    @Override
    public AngularVelocity getVelocity() {
        return rightMotor.getVelocity().getValue();
    }

    @Override
    public void setVoltage(Voltage voltage) {
        rightMotor.setControl(new VoltageOut(voltage));
    }

    @Override
    public Command spinAtVelocityCommand(Supplier<AngularVelocity> goalVelocitySupplier) {
         return run(() -> rightMotor.setControl(flywheelControl.withVelocity(goalVelocitySupplier.get())))
                .withName("spinning at velocity " + goalVelocitySupplier.get().in(RPM) + " RPM");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
         return run(() -> setVoltage(Volts.of(speed.get()*12.0)))
                .withName("spinning at " + speed.get()*100 + " % speed");
    }

    @Override
    public Command coastMotorsCommand() {
        return startEnd(() -> {
            rightMotor.stopMotor();
            leftMotor.stopMotor();
            rightMotor.setNeutralMode(NeutralModeValue.Coast);
            leftMotor.setNeutralMode(NeutralModeValue.Coast);
        }, () -> {
            rightMotor.setNeutralMode(NeutralModeValue.Brake);
            leftMotor.setNeutralMode(NeutralModeValue.Brake);
        }).withName("Coasting motors");
    }

     @Override
    public void simulationPeriodic() {
        sim.setInputVoltage(rightMotor.getSimState().getMotorVoltage());

        sim.update(0.02);
        double angularVelocity = sim.getAngularVelocityRPM() * GEAR_RATIO / 60.0;
        rightMotor.getSimState().setRotorVelocity(angularVelocity);
        leftMotor.getSimState().setRotorVelocity(angularVelocity);
    }
}