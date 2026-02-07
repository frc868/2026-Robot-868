package frc.robot.subsystems;
import static edu.wpi.first.units.Units.Radian;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.AngleAdjust.Constants.*;

import java.util.function.Supplier;

import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.subsystems.BasePivot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.AngleAdjust.Constants.FeedForward;
import frc.robot.subsystems.AngleAdjust.Constants.PID;
import frc.robot.subsystems.AngleAdjust.Constants.POSITIONS;

public class AngleAdjust extends SubsystemBase implements BasePivot<POSITIONS>{
    public static final class Constants {
        public static final double CURRENT_LIMIT = 40;
        public static final boolean STATOR_CURRENT_LIMIT_ENABLED = true;
        public static final double GEAR_RATIO = 1.0;
        public static final double MOTOR_ROTATIONS_TO_RADIANS = GEAR_RATIO * 2 * Math.PI;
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

        public static enum POSITIONS {
            ZERO_POSITION(Radians.of(0)),
            FINAL_POSITION(Radians.of(Math.PI/2));

            public final Angle value;
            private POSITIONS(Angle value){
                this.value=value;
            }
        }
        
    }

    private final TalonFX angleAdjustMotor;
    private final TalonFXConfiguration angleAdjustConfig;

    private final MotionMagicVoltage motionMagicVoltage = new MotionMagicVoltage(0).withEnableFOC(true);
    private final VoltageOut voltageOut = new VoltageOut(0).withEnableFOC(true);

    public AngleAdjust(){
        angleAdjustMotor = new TalonFX(0);
        angleAdjustConfig = new TalonFXConfiguration();
        angleAdjustConfig.CurrentLimits
            .withStatorCurrentLimit(Constants.CURRENT_LIMIT)
            .withStatorCurrentLimitEnable(Constants.STATOR_CURRENT_LIMIT_ENABLED);
        angleAdjustConfig.MotorOutput
            .withInverted(Constants.MOTOR_INVERSION);
        angleAdjustConfig.Feedback.withSensorToMechanismRatio(Constants.MOTOR_ROTATIONS_TO_RADIANS);

        angleAdjustConfig.Slot0
            .withKP(PID.kP)
            .withKI(PID.kI)
            .withKD(PID.kD)
            .withKG(FeedForward.kG)
            .withKS(FeedForward.kS)
            .withKV(FeedForward.kV)
            .withKA(FeedForward.kA);

        angleAdjustMotor.getConfigurator().apply(angleAdjustConfig);
    }


    @Override
    public Angle getPosition() {
        return angleAdjustMotor.getPosition().getValue();
    }

    @Override
    public void resetPosition() {
        angleAdjustMotor.setPosition(Radians.of(0));
        angleAdjustMotor.setControl(motionMagicVoltage.withPosition(Radians.of(0)));
    }

    @Override
    public void setVoltage(Voltage voltage) {
        angleAdjustMotor.setControl(voltageOut.withOutput(
            MathUtil.clamp(voltage.in(Volts),-12,12)
        ));
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        return this.run(()->{
            angleAdjustMotor.setControl(motionMagicVoltage.withPosition(motionMagicVoltage.getPositionMeasure()));
        });
    }

    @Override
    public Command moveToPositionCommand(Supplier<POSITIONS> goalPositionSupplier) {
        return this.runOnce(()->{
            angleAdjustMotor.setControl(motionMagicVoltage.withPosition(goalPositionSupplier.get().value));
        }).andThen(moveToCurrentGoalCommand()).until(
            ()->Math.abs(getPosition().in(Radians)-motionMagicVoltage.Position)<= Constants.TOLERANCE
        );
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Angle> goalPositionSupplier) {
        return this.runOnce(()->{
            angleAdjustMotor.setControl(motionMagicVoltage.withPosition(goalPositionSupplier.get()));
        }).andThen(moveToCurrentGoalCommand()).until(
            ()->Math.abs(getPosition().in(Radians)-motionMagicVoltage.Position)<= Constants.TOLERANCE
        );
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Angle> delta) {
        Angle currentPosition = getPosition();
        return moveToArbitraryPositionCommand(()->currentPosition.plus(delta.get()));
    }

    @Override
    public Command holdCurrentPositionCommand() {
        return this.runOnce(
            ()->angleAdjustMotor.setControl(motionMagicVoltage.withPosition(getPosition())
        )).andThen(moveToCurrentGoalCommand());
    }

    @Override
    public Command resetPositionCommand() {
        return this.runOnce(this::resetPosition);
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return this.runEnd(
            ()->setVoltage(Volts.of(speed.get()/12.0)),
            ()->setVoltage(Volts.of(0))
        );
    }

    @Override
    public Command coastMotorsCommand() {
        TalonFXConfiguration newConfig = angleAdjustConfig.clone();
        newConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        return this.runOnce(()->{
            angleAdjustMotor.getConfigurator().refresh(newConfig);
            angleAdjustMotor.getConfigurator().apply(newConfig);
        }).andThen(this.run(()->setVoltage(Volts.of(0))))
        .withInterruptBehavior(InterruptionBehavior.kCancelIncoming);
    }
}
