package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.RotationsPerSecond;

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

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

@LoggedObject
public class IntakeRollers extends SubsystemBase implements BaseIntake {

public static final class Constants {
    
    public static final int CAN_ID_RIGHT = 8;
    public static final int CAN_ID_LEFT = 9;
    public static final int CURRENT_LIMIT = 20;
    public static final String INTAKE_CAN_BUS = "CANivore";
    public static final Current CURRENT_LIMIT_INTAKE_ROLLERS = Amps.of(40);
    public static final InvertedValue INVERTED_RIGHT_ROLLER = InvertedValue.CounterClockwise_Positive;
    public static final double INTAKE_SENSOR_TO_MECHANISM_RATIO = 1.0; // TODO: Update this value based on the actual mechanism design

    // Gain values for rollers
    public static final double INTAKE_kP = 0.0;
    public static final double INTAKE_kI = 0.0;
    public static final double INTAKE_kD = 0.0;
    public static final double INTAKE_kA = 0.0;
    public static final double INTAKE_kS = 0.0;
    public static final double INTAKE_kV = 0.0;

}
    @Log
    private TalonFX rightRollerMotor;
    @Log
    private TalonFX leftRollerMotor;
    
    private VelocityTorqueCurrentFOC intakeRollersControl;
    @Log
    private AngularVelocity intakeVelocity = RotationsPerSecond.of(50);
    @Log
    private AngularVelocity outtakeVelocity = RotationsPerSecond.of(-50);
    
    public IntakeRollers() {
        rightRollerMotor = new TalonFX(Constants.CAN_ID_RIGHT, Constants.INTAKE_CAN_BUS);
        leftRollerMotor = new TalonFX(Constants.CAN_ID_LEFT, Constants.INTAKE_CAN_BUS);

        TalonFXConfiguration intakeConfig = new TalonFXConfiguration();
        intakeConfig.MotorOutput.withNeutralMode(NeutralModeValue.Brake);

        if (RobotBase.isReal()){
            intakeConfig.CurrentLimits.withSupplyCurrentLimit(Constants.CURRENT_LIMIT_INTAKE_ROLLERS);
            intakeConfig.CurrentLimits.withSupplyCurrentLimitEnable(true); 
        }

        intakeConfig.MotorOutput.withInverted(Constants.INVERTED_RIGHT_ROLLER);
        intakeConfig.Slot0
            .withKP(Constants.INTAKE_kP)
            .withKI(Constants.INTAKE_kI)
            .withKD(Constants.INTAKE_kD)
            .withKA(Constants.INTAKE_kA)
            .withKS(Constants.INTAKE_kS)
            .withKV(Constants.INTAKE_kV);
        
        intakeConfig.Feedback.withSensorToMechanismRatio(Constants.INTAKE_SENSOR_TO_MECHANISM_RATIO);
        rightRollerMotor.getConfigurator().apply(intakeConfig);
        leftRollerMotor.getConfigurator().apply(intakeConfig);
        leftRollerMotor.setControl(new Follower(Constants.CAN_ID_RIGHT, MotorAlignmentValue.Opposed));

        intakeRollersControl = new VelocityTorqueCurrentFOC(RotationsPerSecond.zero());

    }

    @Override
    public Command runRollersCommand() {
        return run(()->rightRollerMotor.setControl(intakeRollersControl.withVelocity(intakeVelocity))).withName("Intaking");
    }

    @Override
    public Command reverseRollersCommand() {
        return run(()->rightRollerMotor.setControl(intakeRollersControl.withVelocity(outtakeVelocity))).withName("Outtaking");
    }

    @Override
    public Command stopRollersCommand() {
        return run(()->rightRollerMotor.setControl(intakeRollersControl.withVelocity(RotationsPerSecond.zero()))).withName("Stopping Intake Rollers");
    }
    
}
