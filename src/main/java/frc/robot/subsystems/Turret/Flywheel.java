package frc.robot.subsystems.Turret;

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
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.MomentOfInertia;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import static edu.wpi.first.units.Units.*;

import java.util.function.Supplier;

import static frc.robot.subsystems.Turret.Flywheel.Constants.*;

@LoggedObject
public class Flywheel extends SubsystemBase implements BaseFlywheel {
    // Constants for the flywheel subsystem
    public static final class Constants {
        // CAN IDs for the flywheel roller motors
        public static final int FLYWHEEL_LEFT_ID = 15;
        public static final int FLYWHEEL_RIGHT_ID = 17;

        // Current Limits for the flywheel roller motors
        public static final Current FLYWHEEL_CURRENT_LIMIT_SUPPLY = Amps.of(40);

        // Flywheel Canbus name
        public static final String FLYWHEEL_CANBUS = "canivore";

        // Flywheel inversions
        public static final InvertedValue FLYWHEEL_RIGHT_INVERTED = InvertedValue.CounterClockwise_Positive;

        // Flywheel sensor to mechanism ratio (encoder counts to roller rotation)
        public static final double FLYWHEEL_SENSOR_TO_MECHANISM_RATIO = 17.0 / 12.0;

        // Flywheel gains
        public static final double KP = 0.0;
        public static final double KS = 0.00;
        public static final double KV = 0.0;
        public static final double KA = 0.0;
        public static final double SIMKP = 40.0;

        // Flywheel system characteristics for simulation
        public static final DCMotor FLYWHEEL_MOTOR = DCMotor.getKrakenX60Foc(2);
        public static final MomentOfInertia FLYWHEEL_MOI = KilogramSquareMeters.of(0.03);

        // Flywheel goal velocities
        public static final AngularVelocity IDLE_VELOCITY = RotationsPerSecond.of(60);
    }

    // Creates things to be later configured
    // Flywheel motors
    @Log
    private TalonFX flywheelRight;
    @Log
    private TalonFX flywheelLeft;
    // Flywheel control
    private VelocityTorqueCurrentFOC flywheelControl = new VelocityTorqueCurrentFOC(RotationsPerSecond.zero());
    private FlywheelSim flywheelSim = new FlywheelSim(
            LinearSystemId.createFlywheelSystem(FLYWHEEL_MOTOR, FLYWHEEL_MOI.in(KilogramSquareMeters),
                    FLYWHEEL_SENSOR_TO_MECHANISM_RATIO),
            FLYWHEEL_MOTOR,
            0.2);

    public Flywheel() {
        // Initializes flywheel motors
        flywheelRight = new TalonFX(FLYWHEEL_RIGHT_ID, FLYWHEEL_CANBUS);
        flywheelLeft = new TalonFX(FLYWHEEL_LEFT_ID, FLYWHEEL_CANBUS);

        // Creates and sets flywheel motor configurations
        TalonFXConfiguration flywheelConfig = new TalonFXConfiguration();
        flywheelConfig.MotorOutput.withNeutralMode(NeutralModeValue.Coast);
        // Only applies current limits if the robot is real, to avoid issues with
        // simulation
        if (RobotBase.isReal()) {
            flywheelConfig.CurrentLimits.withSupplyCurrentLimit(FLYWHEEL_CURRENT_LIMIT_SUPPLY);
            flywheelConfig.CurrentLimits.withSupplyCurrentLimitEnable(true);
        } else {
            flywheelControl.withSlot(1);
        }

        flywheelConfig.Slot1.kP = SIMKP;
        flywheelConfig.Slot0
                .withKP(KP)
                .withKS(KS)
                .withKV(KV)
                .withKA(KA);
        flywheelConfig.MotorOutput.withInverted(FLYWHEEL_RIGHT_INVERTED);
        flywheelConfig.Feedback.withSensorToMechanismRatio(FLYWHEEL_SENSOR_TO_MECHANISM_RATIO);
        flywheelRight.getConfigurator().apply(flywheelConfig);
        flywheelLeft.getConfigurator().apply(flywheelConfig);
        // Sets left motor to follow right motor
        flywheelLeft.setControl(new Follower(FLYWHEEL_RIGHT_ID, MotorAlignmentValue.Opposed));

    }

    @Override
    public AngularVelocity getVelocity() {
        return flywheelRight.getVelocity().getValue();
    }

    @Override
    public void setVoltage(Voltage voltage) {
        flywheelRight.setControl(new VoltageOut(voltage));
    }

    @Override
    public Command spinAtVelocityCommand(Supplier<AngularVelocity> goalVelocitySupplier) {
        return run(() -> flywheelRight.setControl(flywheelControl.withVelocity(goalVelocitySupplier.get())))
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
            flywheelLeft.stopMotor();
            flywheelRight.stopMotor();
            flywheelLeft.setNeutralMode(NeutralModeValue.Coast);
            flywheelRight.setNeutralMode(NeutralModeValue.Coast);
        }, () -> {
            flywheelLeft.setNeutralMode(NeutralModeValue.Brake);
            flywheelRight.setNeutralMode(NeutralModeValue.Brake);
        }).withName("Coasting motors");    
    }

    @Override
    public void simulationPeriodic() {
        flywheelSim.setInputVoltage(flywheelRight.getSimState().getMotorVoltage());

        flywheelSim.update(0.02);
        double angularVelocity = flywheelSim.getAngularVelocityRPM() * FLYWHEEL_SENSOR_TO_MECHANISM_RATIO / 60.0;
        flywheelRight.getSimState().setRotorVelocity(angularVelocity);
        flywheelLeft.getSimState().setRotorVelocity(angularVelocity);
    }

}