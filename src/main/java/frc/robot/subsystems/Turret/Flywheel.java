package frc.robot.subsystems.Turret;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.Turret.Flywheel.Constants.*;

import java.util.function.Supplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.subsystems.BaseFlywheel;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

// Subsystem for controlling turret flywheel rollers
@LoggedObject
public class Flywheel extends SubsystemBase implements BaseFlywheel {

    // Subsystem hardware and tuning constants
    public static final class Constants {
        public static final int CAN_ID_RIGHT = 17;
        public static final int CAN_ID_LEFT = 15;
        public static final Current CURRENT_LIMIT = Amps.of(40);
        public static final String CAN_BUS = "canivore";
        public static final InvertedValue INVERTED = InvertedValue.CounterClockwise_Positive;
        public static final double GEAR_RATIO = 17.0 / 12.0;

        // Real robot PID constants
        public static final double FLYWHEEL_kP = 0.0;
        public static final double FLYWHEEL_kI = 0.0;
        public static final double FLYWHEEL_kD = 0.0;
        public static final double FLYWHEEL_kA = 0.0;
        public static final double FLYWHEEL_kS = 0.0;
        public static final double FLYWHEEL_kV = 0.0;
        
        // Simulation PID constants
        public static final double FLYWHEEL_SIM_kP = 0.0;

        // Simulation physics variables
        public static final DCMotor FLYWHEEL_MOTOR = DCMotor.getKrakenX60Foc(2);
        public static final MomentOfInertia MOI = KilogramSquareMeters.of(0.03);
        public static final AngularVelocity IDLE_VELOCITY = RotationsPerSecond.of(60);
    }

    @Log
    private TalonFX rightMotor;
    @Log
    private TalonFX leftMotor;
    private VelocityTorqueCurrentFOC flywheelControl = new VelocityTorqueCurrentFOC(RotationsPerSecond.zero());

    // Simulation tool for physics modeling
    private FlywheelSim flywheelSim = new FlywheelSim(
            LinearSystemId.createFlywheelSystem(FLYWHEEL_MOTOR, MOI.in(KilogramSquareMeters), GEAR_RATIO),
            FLYWHEEL_MOTOR, 0.02);

    @Log
    private AngularVelocity goalVelocity = RotationsPerSecond.zero();

    // Configures hardware and control profiles
    public Flywheel() {
        rightMotor = new TalonFX(CAN_ID_RIGHT, CAN_BUS);
        leftMotor = new TalonFX(CAN_ID_LEFT, CAN_BUS);
        flywheelControl = new VelocityTorqueCurrentFOC(RotationsPerSecond.zero());

        TalonFXConfiguration flywheelConfig = new TalonFXConfiguration();
        flywheelConfig.MotorOutput.withNeutralMode(NeutralModeValue.Coast);

        // Separate real robot current limits from simulation setup
        if (RobotBase.isReal()) {
            flywheelConfig.CurrentLimits.withSupplyCurrentLimit(CURRENT_LIMIT);
            flywheelConfig.CurrentLimits.withSupplyCurrentLimitEnable(true);
        } else {
            flywheelControl.withSlot(1);
        }

        // Apply real robot slot gains
        flywheelConfig.Slot0
                .withKP(FLYWHEEL_kP)
                .withKI(FLYWHEEL_kI)
                .withKD(FLYWHEEL_kD)
                .withKA(FLYWHEEL_kA)
                .withKS(FLYWHEEL_kS)
                .withKV(FLYWHEEL_kV);
                
        // Apply simulation slot gains
        flywheelConfig.Slot1
                .withKP(FLYWHEEL_SIM_kP);

        // Configure gear ratio and motor direction
        flywheelConfig.Feedback.withSensorToMechanismRatio(GEAR_RATIO);
        flywheelConfig.MotorOutput.withInverted(INVERTED);
        
        rightMotor.getConfigurator().apply(flywheelConfig);
        leftMotor.getConfigurator().apply(flywheelConfig);
        
        leftMotor.setControl(new Follower(CAN_ID_RIGHT, MotorAlignmentValue.Opposed));
    }

    // Returns the physical velocity measurement
    @Override
    public AngularVelocity getVelocity() {
        return rightMotor.getVelocity().getValue();
    }

    // Controls motor with raw voltage values
    @Override
    public void setVoltage(Voltage voltage) {
        rightMotor.setControl(new VoltageOut(voltage));
    }

    // Runs a continuous loop to drive the motor to a target velocity
    @Override
    public Command spinAtVelocityCommand(Supplier<AngularVelocity> goalVelocitySupplier) {
        return run(() -> {
            goalVelocity = goalVelocitySupplier.get();
            rightMotor.setControl(flywheelControl.withVelocity(goalVelocity));
        }).withName("spinning at velocity " + goalVelocitySupplier.get().in(RPM) + " RPM");
    }

    // Converts a percent output speed parameter into active motor voltages
    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return run(() -> setVoltage(Volts.of(speed.get() * 12.0)))
                .withName("spinning at " + speed.get() * 100 + " % speed");
    }

    // Removes brake to allow free manual movement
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

    // Handles physics calculations and simulated encoder telemetry
    @Override
    public void simulationPeriodic() {
        flywheelSim.setInputVoltage(rightMotor.getSimState().getMotorVoltage());
        flywheelSim.update(0.02);
        
        double angularVelocity = flywheelSim.getAngularVelocityRPM() * GEAR_RATIO / 60.0;
        rightMotor.getSimState().setRotorVelocity(angularVelocity);
        leftMotor.getSimState().setRotorVelocity(angularVelocity);
    }
}