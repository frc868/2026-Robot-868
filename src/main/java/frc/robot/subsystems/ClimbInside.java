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
import frc.robot.subsystems.ClimbInside.Constants.PID;
import frc.robot.subsystems.ClimbInside.Constants.FeedForward;


public class ClimbInside extends SubsystemBase implements BaseLinearMechanism<ClimbInside.Constants.Positions>{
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
    private final TalonFX climbInsideMotor;
    private final TalonFXConfiguration climbInsideMotorConfig;

    private final MotionMagicVoltage motionMagicVoltage = new MotionMagicVoltage(0).withEnableFOC(true);
    private final VoltageOut voltageOut = new VoltageOut(0).withEnableFOC(true);

    public ClimbInside(){
        climbInsideMotor = new TalonFX(0);
        climbInsideMotorConfig = new TalonFXConfiguration();
        climbInsideMotorConfig.CurrentLimits
            .withStatorCurrentLimit(Constants.CURRENT_LIMIT)
            .withStatorCurrentLimitEnable(Constants.STATOR_CURRENT_LIMIT_ENABLED);
        climbInsideMotorConfig.MotorOutput
            .withInverted(Constants.MOTOR_INVERSION);
        climbInsideMotorConfig.Feedback.withSensorToMechanismRatio(Constants.ROTATIONS_TO_LINEAR_UNITS);

        climbInsideMotorConfig.Slot0
            .withKP(PID.kP)
            .withKI(PID.kI)
            .withKD(PID.kD)
            .withKG(FeedForward.kG)
            .withKS(FeedForward.kS)
            .withKV(FeedForward.kV)
            .withKA(FeedForward.kA);

        climbInsideMotor.getConfigurator().apply(climbInsideMotorConfig);

    }

    @Override
    public Distance getPosition(){
        return Meters.of(climbInsideMotor.getPosition().getValueAsDouble());
    }

    @Override
    public void resetPosition(){
        climbInsideMotor.setPosition(0);
    }

    @Override
    public void setVoltage(Voltage voltage){
        climbInsideMotor.setControl(voltageOut.withOutput(
            MathUtil.clamp(voltage.in(Volts), -12, 12)
        ));
    }

    public Command setVoltageCommand(Voltage voltage){
        return this.runOnce(()->setVoltage(voltage)).withName("ClimbInside.setVoltageCommand");
    }

    @Override
    public Command moveToCurrentGoalCommand(){
        //This should work with just moving to the motion magic object? (maybe idk)
        return this.run(()->{
            climbInsideMotor.setControl(motionMagicVoltage.withPosition(motionMagicVoltage.Position));
        }).withName("ClimbInside.moveToCurrentGoalCommand");
    }

    @Override
    public Command moveToPositionCommand(Supplier<Constants.Positions> goalPositionSupplier){
        return this.runOnce(()->{
            climbInsideMotor.setControl(motionMagicVoltage.withPosition(goalPositionSupplier.get().value));
        }).andThen(moveToCurrentGoalCommand()).until(
            ()->Math.abs(getPosition().in(Meters)-motionMagicVoltage.Position)<= Constants.TOLERANCE
        ).withName("ClimbInside.moveToPositionCommand");
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Distance> goalPositionSupplier){
        return this.runOnce(()->{
            climbInsideMotor.setControl(motionMagicVoltage.withPosition(goalPositionSupplier.get().in(Meters)));
        }).andThen(moveToCurrentGoalCommand()).until(
            ()->Math.abs(getPosition().in(Meters)-motionMagicVoltage.Position)<= Constants.TOLERANCE
        ).withName("ClimbInside.moveToArbitraryPositionCommand");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Distance> delta){
        Distance currentPosition = getPosition();
        return moveToArbitraryPositionCommand(()->currentPosition.plus(delta.get()))
            .withName("ClimbInside.movePositionDeltaCommand");
    }

    @Override
    public Command holdCurrentPositionCommand(){
        return this.runOnce(
            ()->climbInsideMotor.setControl(motionMagicVoltage.withPosition(getPosition().in(Meters))
        )).andThen(moveToCurrentGoalCommand()).withName("ClimbInside.holdCurrentPositionCommand");
    }

    @Override
    public Command resetPositionCommand(){
        return this.runOnce(this::resetPosition).withName("ClimbInside.resetPositionCommand");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed){
        return this.runEnd(
            ()->setVoltage(Volts.of(speed.get()/12.0)),
            ()->setVoltage(Volts.of(0))
        ).withName("ClimbInside.setOverridenSpeedCommand");
    }

    @Override
    public Command coastMotorsCommand(){
        TalonFXConfiguration newConfig = climbInsideMotorConfig.clone();
        newConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        return this.runOnce(()->{
            climbInsideMotor.getConfigurator().refresh(newConfig);
            climbInsideMotor.getConfigurator().apply(newConfig);
        }).andThen(setVoltageCommand(Volts.of(0)).repeatedly())
        .withInterruptBehavior(InterruptionBehavior.kCancelIncoming)
        .withName("ClimbInside.coastMotorsCommand");
    }
    
}
