package frc.robot.subsystems;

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

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.KilogramSquareMeters;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static frc.robot.subsystems.IntakeRollers.Constants.*;
@LoggedObject
public class IntakeRollers extends SubsystemBase implements BaseIntake {
    //Constants for the intake rollers subsystem
    public static final class Constants{
        //CAN IDs for the intake roller motors
        public static final int INTAKE_LEFT_ID = 0;
        public static final int INTAKE_RIGHT_ID = 0;

        //Current Limits for the intake roller motors
        public static final Current INTAKE_CURRENT_LIMIT_SUPPLY = Amps.of(40);

        //Intake Canbus name
        public static final String INTAKE_CANBUS = "rio";

        //Intake inversions
        public static final InvertedValue INTAKE_RIGHT_INVERTED = InvertedValue.CounterClockwise_Positive;

        //Intake sensor to mechanism ratio (encoder counts to roller rotation)
        public static final double INTAKE_SENSOR_TO_MECHANISM_RATIO = 1.5;

        //Intake gains
        public static final double INTAKE_KP = 10;
        public static final double INTAKE_KS = 0.5;
        public static final double INTAKE_KV = 3.64;
        public static final double INTAKE_KA = 0.0;

        //Intake system characteristics for simulation
        public static final DCMotor INTAKE_MOTOR = DCMotor.getKrakenX60Foc(2);
        public static final MomentOfInertia INTAKE_MOI = KilogramSquareMeters.of(0.0003025894);

        //Intake goal velocities
        public static final AngularVelocity intakeVelo = RotationsPerSecond.of(20);
        public static final AngularVelocity outtakeVelo = RotationsPerSecond.of(-20);
    }
    //Creates things to be later configured
    //Intake motors
    @Log
    private TalonFX intakeRight;
    @Log
    private TalonFX intakeLeft;
    //Intake control
    private VelocityTorqueCurrentFOC intakeControl;
    //Intake goal velocities
    @Log
    private AngularVelocity goalVelocity;
    private FlywheelSim intakeSim;
    public IntakeRollers() {
        //Initializes intake motors
        intakeRight = new TalonFX(Constants.INTAKE_RIGHT_ID,INTAKE_CANBUS);
        intakeLeft = new TalonFX(Constants.INTAKE_LEFT_ID,INTAKE_CANBUS);

        //Creates and sets intake motor configurations
        TalonFXConfiguration intakeConfig = new TalonFXConfiguration();
        intakeConfig.MotorOutput.withNeutralMode(NeutralModeValue.Brake);
        //Only applies current limits if the robot is real, to avoid issues with simulation
        if(RobotBase.isReal()){
            intakeConfig.CurrentLimits.withSupplyCurrentLimit(INTAKE_CURRENT_LIMIT_SUPPLY);
            intakeConfig.CurrentLimits.withSupplyCurrentLimitEnable(true);
        }
        intakeConfig.MotorOutput.withInverted(INTAKE_RIGHT_INVERTED);
        intakeConfig.Slot0
            .withKP(INTAKE_KP)
            .withKS(INTAKE_KS)
            .withKV(INTAKE_KV)
            .withKA(INTAKE_KA);
        intakeConfig.Feedback.withSensorToMechanismRatio(INTAKE_SENSOR_TO_MECHANISM_RATIO);
        intakeRight.getConfigurator().apply(intakeConfig);
        intakeLeft.getConfigurator().apply(intakeConfig);
        //Sets left motor to follow right motor
        intakeLeft.setControl(new Follower(INTAKE_RIGHT_ID, MotorAlignmentValue.Opposed));

        intakeControl = new VelocityTorqueCurrentFOC(RotationsPerSecond.zero());

        intakeSim = new FlywheelSim(
            LinearSystemId.createFlywheelSystem(INTAKE_MOTOR, INTAKE_MOI.in(KilogramSquareMeters), INTAKE_SENSOR_TO_MECHANISM_RATIO), 
            INTAKE_MOTOR,
             0.02);
    }

    @Override
    public Command runRollersCommand() {
        return run(() -> intakeRight.setControl(intakeControl.withVelocity(intakeVelo))).withName("Intaking");
    }

    @Override
    public Command reverseRollersCommand() {
        return run(() -> intakeRight.setControl(intakeControl.withVelocity(outtakeVelo))).withName("Outtaking");
    }

    @Override
    public Command stopRollersCommand() {
        return run(() -> intakeRight.setControl(intakeControl.withVelocity(RotationsPerSecond.zero()))).withName("Stopping");
    }
    @Override
    public void simulationPeriodic() {
        intakeSim.setInput(intakeRight.getSimState().getMotorVoltage());
        intakeSim.update(0.02);
        intakeRight.getSimState().setRotorVelocity(intakeSim.getAngularVelocity());
        intakeRight.getSimState().setRotorAcceleration(intakeSim.getAngularAcceleration());
    }
    @Override
    public void periodic() {
        goalVelocity = intakeControl.getVelocityMeasure();
    }
}
