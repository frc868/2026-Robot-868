package frc.robot.subsystems;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Volts;

import java.util.function.Supplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.subsystems.BaseLinearMechanism;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import frc.robot.subsystems.AutoClimb.Constants.PID;
import frc.robot.subsystems.AutoClimb.Constants.FeedForward;


public class AutoClimb extends SubsystemBase implements BaseLinearMechanism<AutoClimb.Constants.Positions>{
    public static class Constants{
        public static final double CURRENT_LIMIT = 40;
        public static final boolean STATOR_CURRENT_LIMIT_ENABLED = true;
        public static final double GEAR_RATIO = 1.0;
        public static final double RADIUS = 1.0;
        public static final double ROTATIONS_TO_LINEAR_UNITS = GEAR_RATIO * 2 * Math.PI  * RADIUS;
        public static final InvertedValue MOTOR_INVERSION = InvertedValue.Clockwise_Positive;
        private static final double TOLERANCE = 0.0;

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
            LOW(0.0),
            HIGH(1.0);

            private double value;
            Positions(double value){
                this.value = value;
            }
        }
    }
    private final TalonFX autoClimbMotor;
    private final TalonFXConfiguration autoClimbMotorConfig;

    private final MotionMagicVoltage motionMagicVoltage = new MotionMagicVoltage(0).withEnableFOC(true);
    private final VoltageOut voltageOut = new VoltageOut(0).withEnableFOC(true);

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
    public Distance getPosition(){
        return Meters.of(autoClimbMotor.getPosition().getValueAsDouble());
    }

    @Override
    public void resetPosition(){
        autoClimbMotor.setPosition(0);
    }

    @Override
    public void setVoltage(Voltage voltage){
        autoClimbMotor.setControl(voltageOut.withOutput(
            MathUtil.clamp(voltage.in(Volts), -12, 12)
        ));
    }

    public Command setVoltageCommand(Voltage voltage){
        return this.runOnce(()->setVoltage(voltage)).withName("AutoClimb.setVoltageCommand");
    }

    @Override
    public Command moveToCurrentGoalCommand(){
        //This should work with just moving to the motion magic object? (maybe idk)
        return this.run(()->{
            autoClimbMotor.setControl(motionMagicVoltage.withPosition(motionMagicVoltage.Position));
        }).withName("AutoClimb.moveToCurrentGoalCommand");
    }

    @Override
    public Command moveToPositionCommand(Supplier<Constants.Positions> goalPositionSupplier){
        return this.runOnce(()->{
            autoClimbMotor.setControl(motionMagicVoltage.withPosition(goalPositionSupplier.get().value));
        }).andThen(moveToCurrentGoalCommand()).until(
            ()->Math.abs(getPosition().in(Meters)-motionMagicVoltage.Position)<= Constants.TOLERANCE
        ).withName("AutoClimb.moveToPositionCommand");
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Distance> goalPositionSupplier){
        return this.runOnce(()->{
            autoClimbMotor.setControl(motionMagicVoltage.withPosition(goalPositionSupplier.get().in(Meters)));
        }).andThen(moveToCurrentGoalCommand()).until(
            ()->Math.abs(getPosition().in(Meters)-motionMagicVoltage.Position)<= Constants.TOLERANCE
        ).withName("AutoClimb.moveToArbitraryPositionCommand");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Distance> delta){
        Distance currentPosition = getPosition();
        return moveToArbitraryPositionCommand(()->currentPosition.plus(delta.get()))
            .withName("AutoClimb.movePositionDeltaCommand");
    }

    @Override
    public Command holdCurrentPositionCommand(){
        return this.runOnce(
            ()->autoClimbMotor.setControl(motionMagicVoltage.withPosition(getPosition().in(Meters))
        )).andThen(moveToCurrentGoalCommand()).withName("AutoClimb.holdCurrentPositionCommand");
    }

    @Override
    public Command resetPositionCommand(){
        return this.runOnce(this::resetPosition).withName("AutoClimb.resetPositionCommand");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed){
        return this.runEnd(
            ()->setVoltage(Volts.of(speed.get()/12.0)),
            ()->setVoltage(Volts.of(0))
        ).withName("AutoClimb.setOverridenSpeedCommand");
    }

    @Override
    public Command coastMotorsCommand(){
        TalonFXConfiguration newConfig = autoClimbMotorConfig.clone();
        newConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        return this.runOnce(()->{
            autoClimbMotor.getConfigurator().refresh(newConfig);
            autoClimbMotor.getConfigurator().apply(newConfig);
        }).andThen(setVoltageCommand(Volts.of(0)).repeatedly())
        .withInterruptBehavior(InterruptionBehavior.kCancelIncoming)
        .withName("AutoClimb.coastMotorsCommand");
    }
    
}
