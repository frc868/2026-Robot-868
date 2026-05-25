package frc.robot.subsystems.Hopper;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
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

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.Hopper.Feeder.Constants.*;

public class Feeder extends SubsystemBase implements BaseIntake{
    public static final class Constants{
        //CAN IDs for the feeder motors
        public static final int FEEDER_ID = 9;

        //Current Limits for the feeder motors
        public static final Current FEEDER_CURRENT_LIMIT_SUPPLY = Amps.of(40);

        //Feeder Canbus name
        public static final String FEEDER_CANBUS = "canivore";
        
        //Feeder inversions
        public static final InvertedValue FEEDER_RIGHT_INVERTED = InvertedValue.CounterClockwise_Positive;

        //Feeder sensor to mechanism ratio 
        public static final double FEEDER_SENSOR_TO_MECHANISM_RATIO = 5.0;

        //Feeder gains
        public static final double KP = 0.0;
        public static final double KS = 0.0;
        public static final double KV = 0.0;
        public static final double KA = 0.0;

        //Feeder system characteristics for simulation
        public static final DCMotor FEEDER_MOTOR = DCMotor.getKrakenX60Foc(1);
        public static final MomentOfInertia FEEDER_MOI = KilogramSquareMeters.of(0.00113);

        //Feeder goal velocities
        public static final AngularVelocity feederVelo = RotationsPerSecond.of(15);
        public static final AngularVelocity outtakeVelo = RotationsPerSecond.of(-15);
    }

    @Log
    private TalonFX feederMotor;
    private VelocityTorqueCurrentFOC intakeControl;
    //Feeder goal velocities
    @Log
    private AngularVelocity goalVelocity = RotationsPerSecond.zero();
    private FlywheelSim intakeSim;

    public Feeder() {
        // Initialize feeder motor
        feederMotor = new TalonFX(FEEDER_ID, FEEDER_CANBUS);

        // Configure motor
        TalonFXConfiguration feederConfig = new TalonFXConfiguration();
        feederConfig.MotorOutput.withNeutralMode(NeutralModeValue.Coast);

        // Only apply current limits on real robot
        if (RobotBase.isReal()) {
            feederConfig.CurrentLimits.withSupplyCurrentLimit(FEEDER_CURRENT_LIMIT_SUPPLY);
            feederConfig.CurrentLimits.withSupplyCurrentLimitEnable(true);
        }

        feederConfig.Slot0
            .withKP(KP)
            .withKS(KS)
            .withKV(KV)
            .withKA(KA);
        feederConfig.MotorOutput.withInverted(FEEDER_RIGHT_INVERTED);
        feederConfig.Feedback.withSensorToMechanismRatio(FEEDER_SENSOR_TO_MECHANISM_RATIO);
        feederMotor.getConfigurator().apply(feederConfig);

        // Control and simulation
        intakeControl = new VelocityTorqueCurrentFOC(RotationsPerSecond.zero());

        intakeSim = new FlywheelSim(
            LinearSystemId.createFlywheelSystem(FEEDER_MOTOR, FEEDER_MOI.in(KilogramSquareMeters), FEEDER_SENSOR_TO_MECHANISM_RATIO),
            FEEDER_MOTOR,
            0.2
        );
    }


    @Override
    public Command runRollersCommand() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'runRollersCommand'");
    }

    @Override
    public Command reverseRollersCommand() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'reverseRollersCommand'");
    }

    @Override
    public Command stopRollersCommand() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'stopRollersCommand'");
    }
    
}
