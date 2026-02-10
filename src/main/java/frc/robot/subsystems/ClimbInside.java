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


public class ClimbInside extends SubsystemBase implements BaseLinearMechanism<ClimbInside.Constants.Positions>{ // FIXME please statically import your constants class so that you can only plug in the enum name
    public static class Constants{
        public static final double CURRENT_LIMIT = 40;
        public static final boolean STATOR_CURRENT_LIMIT_ENABLED = true; // FIXME should not be a constant but rather hardcoded in config
        public static final double GEAR_RATIO = 1.0;
        public static final double RADIUS = 1.0; // FIXME assuming this is the spool radius I believe it to be, rename it DRUM_RADIUS and make it a Distance
        public static final double ROTATIONS_TO_LINEAR_UNITS = GEAR_RATIO * 2 * Math.PI  * RADIUS; // FIXME rename ENCODER_ROTATIONS_TO_METERS
        public static final InvertedValue MOTOR_INVERSION = InvertedValue.Clockwise_Positive; // FIXME rename INVERSION
        private static final double TOLERANCE = 0.0; // FIXME should be a Distance

        public static final class PID{ // FIXME please move motion control gains to constants rather than a subclass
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
    private final TalonFX climbInsideMotor; // FIXME rename motor
    private final TalonFXConfiguration climbInsideMotorConfig; // FIXME rename motorConfig and move completely into constructor

    private final MotionMagicVoltage motionMagicVoltage = new MotionMagicVoltage(0).withEnableFOC(true); // FIXME rename positionRequest
    private final VoltageOut voltageOut = new VoltageOut(0).withEnableFOC(true); // FIXME rename voltageRequest

    public ClimbInside(){
        climbInsideMotor = new TalonFX(0); // FIXME use a constant, CAN_ID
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
        climbInsideMotor.setPosition(0); // FIXME please make ZERO a position of the enum
    }

    @Override
    public void setVoltage(Voltage voltage){
        climbInsideMotor.setControl(voltageOut.withOutput(
            MathUtil.clamp(voltage.in(Volts), -12, 12)
        ));
    }

    public Command setVoltageCommand(Voltage voltage){
        return this.runOnce(()->setVoltage(voltage)).withName("ClimbInside.setVoltageCommand"); // FIXME you shouldn't need 'this' here and camelcase climbInside
    }

    @Override
    public Command moveToCurrentGoalCommand(){
        //This should work with just moving to the motion magic object? (maybe idk)
        return this.run(()->{ // FIXME you shouldn't need 'this' here
            climbInsideMotor.setControl(motionMagicVoltage.withPosition(motionMagicVoltage.Position));
        }).withName("ClimbInside.moveToCurrentGoalCommand"); // FIXME camelcase climbInside
    }

    @Override
    public Command moveToPositionCommand(Supplier<Constants.Positions> goalPositionSupplier){
        return this.runOnce(()->{ // FIXME you shouldn't need 'this' here
            climbInsideMotor.setControl(motionMagicVoltage.withPosition(goalPositionSupplier.get().value));
        }).andThen(moveToCurrentGoalCommand()).until(
            ()->Math.abs(getPosition().in(Meters)-motionMagicVoltage.Position)<= Constants.TOLERANCE // FIXME there has to be a built-in boolean for this
        ).withName("ClimbInside.moveToPositionCommand"); // FIXME camelcase climbInside
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Distance> goalPositionSupplier){
        return this.runOnce(()->{ // FIXME you shouldn't need 'this' here
            climbInsideMotor.setControl(motionMagicVoltage.withPosition(goalPositionSupplier.get().in(Meters)));
        }).andThen(moveToCurrentGoalCommand()).until(
            ()->Math.abs(getPosition().in(Meters)-motionMagicVoltage.Position)<= Constants.TOLERANCE // FIXME there has to be a built-in boolean for this
        ).withName("ClimbInside.moveToArbitraryPositionCommand"); // FIXME camelcase climbInside
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Distance> delta){
        Distance currentPosition = getPosition();
        return moveToArbitraryPositionCommand(()->currentPosition.plus(delta.get())) // FIXME please simply replace currentPosition with getPosition()
            .withName("ClimbInside.movePositionDeltaCommand");  // FIXME camelcase climbInside
    }

    @Override
    public Command holdCurrentPositionCommand(){
        return this.runOnce( // FIXME you shouldn't need 'this' here
            ()->climbInsideMotor.setControl(motionMagicVoltage.withPosition(getPosition().in(Meters))
        )).andThen(moveToCurrentGoalCommand()).withName("ClimbInside.holdCurrentPositionCommand"); // FIXME camelcase climbInside
    }

    @Override
    public Command resetPositionCommand(){
        return this.runOnce(this::resetPosition).withName("ClimbInside.resetPositionCommand"); // FIXME you shouldn't need 'this' here
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed){
        return this.runEnd( // FIXME you shouldn't need 'this' here
            ()->setVoltage(Volts.of(speed.get()/12.0)),
            ()->setVoltage(Volts.of(0))
        ).withName("ClimbInside.setOverridenSpeedCommand");  // FIXME camelcase climbInside
    }

    @Override
    public Command coastMotorsCommand(){
        TalonFXConfiguration newConfig = climbInsideMotorConfig.clone(); // FIXME you don't need a config, just use motor.setNeutralMode()
        newConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        return this.runOnce(()->{ // FIXME you shouldn't need 'this' here
            climbInsideMotor.getConfigurator().refresh(newConfig);
            climbInsideMotor.getConfigurator().apply(newConfig);
        }).andThen(setVoltageCommand(Volts.of(0)).repeatedly())
        .withInterruptBehavior(InterruptionBehavior.kCancelIncoming)
        .withName("ClimbInside.coastMotorsCommand"); // FIXME camelcase climbInside
    }
    
}

// FIXME please generally add javadocs to every class, method, and variable EXCEPT those overriden from houndutil

// FIXME before submitting your PR please right click and select "Format Document"