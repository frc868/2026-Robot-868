package frc.robot.subsystems;
import java.util.function.Supplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.swerve.utility.WheelForceCalculator.Feedforwards;
import com.techhounds.houndutil.houndlib.subsystems.BaseLinearMechanism;

import edu.wpi.first.units.measure.Current;
import edu.wpi.first.wpilibj2.command.Command;

import frc.robot.subsystems.AutoClimb.Constants.PID;
import frc.robot.subsystems.AutoClimb.Constants.FeedForward;


public class AutoClimb implements BaseLinearMechanism<AutoClimb.Constants.Positions>{
    public static class Constants{
        public static final double CURRENT_LIMIT = 40;
        public static final boolean STATOR_CURRENT_LIMIT_ENABLED = true;
        public static final double GEAR_RATIO = 1.0;
        public static final double RADIUS = 1.0;
        public static final double ROTATIONS_TO_LINEAR_UNITS = GEAR_RATIO * 2 * Math.PI  * RADIUS;
        public static final InvertedValue MOTOR_INVERSION = InvertedValue.Clockwise_Positive;

        public static final class PID{
            public static final double kP = 0.0;
            public static final double kI = 0.0;
            public static final double kD = 0.0;
        }
        public static final class FeedForward{
            public static final double kG = 0.0;
            public static final double kS = 0.0;
            public static final double kV = 0.0;
            public static final double kA = 0.0;
        }

        public enum Positions{

        }
    }
    private final TalonFX autoClimbMotor;
    private final TalonFXConfiguration autoClimbMotorConfig;

    public AutoClimb(){
        autoClimbMotor = new TalonFX(0);
        autoClimbMotorConfig = new TalonFXConfiguration();
        autoClimbMotorConfig.CurrentLimits
            .withStatorCurrentLimit(Constants.CURRENT_LIMIT)
            .withStatorCurrentLimitEnable(Constants.STATOR_CURRENT_LIMIT_ENABLED);
        autoClimbMotorConfig.MotorOutput
            .withInverted(Constants.MOTOR_INVERSION);
        autoClimbMotorConfig.Feedback.withSensorToMechanismRatio(Constants.ROTATIONS_TO_LINEAR_UNITS);

        autoClimbMotorConfig.Slot0
            .withKP(PID.kP)
            .withKI(PID.kI)
            .withKD(PID.kD)
            .withKG(FeedForward.kG)
            .withKS(FeedForward.kS)
            .withKV(FeedForward.kV)
            .withKA(FeedForward.kA);

        autoClimbMotor.getConfigurator().apply(autoClimbMotorConfig);

    }

    @Override
    public double getPosition(){
        throw new UnsupportedOperationException("son im crine");
    }

    @Override
    public void resetPosition(){
        throw new UnsupportedOperationException("ts aint implemented");
    }

    @Override
    public void setVoltage(double voltage){
        throw new UnsupportedOperationException("what r u even doing");
    }

    @Override
    public Command moveToCurrentGoalCommand(){
        throw new UnsupportedOperationException("flowkenuinely bugging");
    }

    @Override
    public Command moveToPositionCommand(Supplier<Constants.Positions> goalPositionSupplier){
        autoClimbMotor.setVoltage(12);
        throw new UnsupportedOperationException("sigma boy");
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Double> goalPositionSupplier){
        throw new UnsupportedOperationException("big 26");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Double> delta){
        throw new UnsupportedOperationException("pe playlist when the");
    }

    @Override
    public Command holdCurrentPositionCommand(){
        throw new UnsupportedOperationException("ok im too bored to change the other messages");
    }

    @Override
    public Command resetPositionCommand(){
        throw new UnsupportedOperationException("ts aint implemented");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed){
        throw new UnsupportedOperationException("ts aint implemented");
    }

    @Override
    public Command coastMotorsCommand(){
        throw new UnsupportedOperationException("ts aint implemented");
    }
    
}
