package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.KilogramSquareMeters;
import static edu.wpi.first.units.Units.RotationsPerSecond;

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
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.MomentOfInertia;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import static frc.robot.subsystems.IntakeRollers.Constants.*;


@LoggedObject
public class IntakeRollers extends SubsystemBase implements BaseIntake {

public static final class Constants {
    
    public static final int CAN_ID_RIGHT = 8;
    public static final int CAN_ID_LEFT = 9;
    public static final int CURRENT_LIMIT = 20;
    public static final String INTAKE_CAN_BUS = "CANivore";
    public static final Current CURRENT_LIMIT_INTAKE_ROLLERS = Amps.of(40);
    public static final InvertedValue INVERTED_RIGHT_ROLLER = InvertedValue.CounterClockwise_Positive;
    public static final double INTAKE_SENSOR_TO_MECHANISM_RATIO = 1.5;

    // Gain values for rollers
    public static final double INTAKE_kP = 0.0;
    public static final double INTAKE_kI = 0.0;
    public static final double INTAKE_kD = 0.0;
    public static final double INTAKE_kA = 0.0;
    public static final double INTAKE_kS = 0.0;
    public static final double INTAKE_kV = 0.0;

    public static final DCMotor INTAKE_MOTOR = DCMotor.getKrakenX60Foc(2);
    public static final MomentOfInertia INTAKE_ROLLER_MOI = KilogramSquareMeters.of(0.0003025894*5);

}
    @Log
    private TalonFX rightRollerMotor;
    @Log
    private TalonFX leftRollerMotor;
    
    private VelocityTorqueCurrentFOC intakeRollersControl;
    @Log
    private AngularVelocity intakeVelocity = RotationsPerSecond.of(20);
    @Log
    private AngularVelocity outtakeVelocity = RotationsPerSecond.of(-20);
    
    private FlywheelSim intakeRollerSim;
    
    public IntakeRollers() {
        rightRollerMotor = new TalonFX(CAN_ID_RIGHT, INTAKE_CAN_BUS);
        leftRollerMotor = new TalonFX(CAN_ID_LEFT, INTAKE_CAN_BUS);

        TalonFXConfiguration intakeConfig = new TalonFXConfiguration();
        intakeConfig.MotorOutput.withNeutralMode(NeutralModeValue.Brake);

        if (RobotBase.isReal()){
            intakeConfig.CurrentLimits.withSupplyCurrentLimit(CURRENT_LIMIT_INTAKE_ROLLERS);
            intakeConfig.CurrentLimits.withSupplyCurrentLimitEnable(true); 
        }

        intakeConfig.MotorOutput.withInverted(INVERTED_RIGHT_ROLLER);
        intakeConfig.Slot0
            .withKP(INTAKE_kP)
            .withKI(INTAKE_kI)
            .withKD(INTAKE_kD)
            .withKA(INTAKE_kA)
            .withKS(INTAKE_kS)
            .withKV(INTAKE_kV);
        
        intakeConfig.Feedback.withSensorToMechanismRatio(INTAKE_SENSOR_TO_MECHANISM_RATIO);
        rightRollerMotor.getConfigurator().apply(intakeConfig);
        leftRollerMotor.getConfigurator().apply(intakeConfig);
        leftRollerMotor.setControl(new Follower(CAN_ID_RIGHT, MotorAlignmentValue.Opposed));

        intakeRollersControl = new VelocityTorqueCurrentFOC(RotationsPerSecond.zero());
        
        intakeRollerSim = new FlywheelSim(
            LinearSystemId.createFlywheelSystem(INTAKE_MOTOR, INTAKE_ROLLER_MOI.in(KilogramSquareMeters), INTAKE_SENSOR_TO_MECHANISM_RATIO),
            INTAKE_MOTOR, 0.02
            );

    }

    @Override
    public Command runRollersCommand() {
        return run (()->rightRollerMotor.setControl(new VoltageOut(12.0))).withName("Intaking at full voltage");
        // return run(()->rightRollerMotor.setControl(intakeRollersControl.withVelocity(intakeVelocity))).withName("Intaking");
    }

    @Override
    public Command reverseRollersCommand() {
        return run(()->rightRollerMotor.setControl(intakeRollersControl.withVelocity(outtakeVelocity))).withName("Outtaking");
    }

    @Override
    public Command stopRollersCommand() {
        return run(()->rightRollerMotor.setControl(intakeRollersControl.withVelocity(RotationsPerSecond.zero()))).withName("Stopping Intake Rollers");
    }
    
     @Override
     public void simulationPeriodic(){
        intakeRollerSim.setInput(rightRollerMotor.getSimState().getMotorVoltage());
        intakeRollerSim.update(0.02);
        rightRollerMotor.getSimState().setRotorVelocity(intakeRollerSim.getAngularVelocity());
        rightRollerMotor.getSimState().setRotorAcceleration(intakeRollerSim.getAngularAcceleration());
     }
    
}
