package frc.robot.subsystems.Hopper;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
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
import static frc.robot.subsystems.Hopper.Hopper.Constants.*;
@LoggedObject
public class Hopper extends SubsystemBase implements BaseIntake {
    public static final class Constants {
        // CAN IDs for the hopper motors
        public static final int HOPPER_ID = 1;

        // Current Limits for the hopper motors
        public static final Current HOPPER_CURRENT_LIMIT_SUPPLY = Amps.of(40);

        // Hopper Canbus name
        public static final String HOPPER_CANBUS = "canivore";

        // Hopper inversions
        public static final InvertedValue HOPPER_INVERTED = InvertedValue.CounterClockwise_Positive;

        // Hopper sensor to mechanism ratio
        public static final double HOPPER_SENSOR_TO_MECHANISM_RATIO = 12.0/7.0;

        // Hopper gains
        public static final double KP = 0.0;
        public static final double KS = 0.0;
        public static final double KV = 0.0;
        public static final double KA = 0.0;
        public static final double SIMKP = 40.0;

        // Hopper system characteristics for simulation
        public static final DCMotor HOPPER_MOTOR = DCMotor.getKrakenX60Foc(1);
        public static final MomentOfInertia HOPPER_MOI = KilogramSquareMeters.of(0.00213);

        // Hopper goal velocities
        public static final AngularVelocity feedVelo = RotationsPerSecond.of(35);
        public static final AngularVelocity reverseVelo = RotationsPerSecond.of(-35);
    }

    @Log
    private TalonFX hopperMotor;
    private VelocityTorqueCurrentFOC hopperControl = new VelocityTorqueCurrentFOC(RotationsPerSecond.zero());
    // Hopper goal velocities
    @Log
    private AngularVelocity goalVelocity = RotationsPerSecond.zero();
    private FlywheelSim hopperSim = new FlywheelSim(
                LinearSystemId.createFlywheelSystem(HOPPER_MOTOR, HOPPER_MOI.in(KilogramSquareMeters),
                        HOPPER_SENSOR_TO_MECHANISM_RATIO),
                HOPPER_MOTOR,
                0.0);

    public Hopper() {
        // Initialize hopper motor
        hopperMotor = new TalonFX(HOPPER_ID, HOPPER_CANBUS);

        // Configure motor
        TalonFXConfiguration hopperConfig = new TalonFXConfiguration();
        hopperConfig.MotorOutput.withNeutralMode(NeutralModeValue.Coast);

        // Only apply current limits on real robot
        if (RobotBase.isReal()) {
            hopperConfig.CurrentLimits.withSupplyCurrentLimit(HOPPER_CURRENT_LIMIT_SUPPLY);
            hopperConfig.CurrentLimits.withSupplyCurrentLimitEnable(true);
        }else{
            hopperControl.withSlot(1);
        }

        hopperConfig.Slot0
                .withKP(KP)
                .withKS(KS)
                .withKV(KV)
                .withKA(KA);
        hopperConfig.Slot1.withKP(SIMKP);
        hopperConfig.MotorOutput.withInverted(HOPPER_INVERTED);
        hopperConfig.Feedback.withSensorToMechanismRatio(HOPPER_SENSOR_TO_MECHANISM_RATIO);
        hopperMotor.getConfigurator().apply(hopperConfig);

    }

    @Override
    public Command runRollersCommand() {
        return run(() -> hopperMotor.setControl(hopperControl.withVelocity(feedVelo))).withName("Intaking");
    }

    @Override
    public Command reverseRollersCommand() {
        return run(() -> hopperMotor.setControl(hopperControl.withVelocity(reverseVelo))).withName("Reversing");
    }

    @Override
    public Command stopRollersCommand() {
        return run(() -> hopperMotor.stopMotor()).withName("Stopping");
    }
    public Command coastMotorsCommand() {
        return startEnd(() -> {
            hopperMotor.stopMotor();
            hopperMotor.setNeutralMode(NeutralModeValue.Coast);
        }, () -> {
            hopperMotor.setNeutralMode(NeutralModeValue.Brake);
        }).withName("Coasting motors");
    }
    @Override
    public void simulationPeriodic() {
        hopperSim.setInputVoltage(hopperMotor.getSimState().getMotorVoltage());
        hopperSim.update(0.02);
        double angularVelocity = hopperSim.getAngularVelocityRPM()*HOPPER_SENSOR_TO_MECHANISM_RATIO/60.0;
        hopperMotor.getSimState().setRotorVelocity(angularVelocity);
    }

}

