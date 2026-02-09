package frc.robot.subsystems;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.Volts;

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
import frc.robot.subsystems.ShooterHood.Constants.FeedForward;
import frc.robot.subsystems.ShooterHood.Constants.PID;
import frc.robot.subsystems.ShooterHood.Constants.POSITIONS;

public class ShooterHood extends SubsystemBase implements BasePivot<POSITIONS>{
    public static final class Constants {
        public static final double CURRENT_LIMIT = 40; // FIXME should be Current, not double
        public static final boolean STATOR_CURRENT_LIMIT_ENABLED = true; // FIXME should not be a constant but rather hard coded in config
        public static final double GEAR_RATIO = 1.0;
        public static final double MOTOR_ROTATIONS_TO_RADIANS = GEAR_RATIO * 2 * Math.PI; // FIXME rename ENCODER_ROTATIONS_TO_RADIANS
        public static final InvertedValue MOTOR_INVERSION = InvertedValue.Clockwise_Positive; // FIXME rename INVERSION
        private static final double TOLERANCE = 0.0; // FIXME should be Angle, not double

        public static final class PID{
            public static final double kP = 0.0; // TODO
            public static final double kI = 0.0; // TODO
            public static final double kD = 0.0; // TODO
        }
        public static final class FeedForward{
            public static final double kG = 0.0; // TODO
            public static final double kS = 0.0; // TODO
            public static final double kV = 0.0; // TODO
            public static final double kA = 0.0; // TODO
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

    private final TalonFX shooterHoodMotor; // FIXME only one motor so rename motor
    private final TalonFXConfiguration shooterHoodConfig; // FIXME only one motor so rename motorConfig

    private final MotionMagicVoltage motionMagicVoltage = new MotionMagicVoltage(0).withEnableFOC(true); // FIXME rename positionRequest
    private final VoltageOut voltageOut = new VoltageOut(0).withEnableFOC(true); // FIXME rename voltageRequest

    public ShooterHood(){
        shooterHoodMotor = new TalonFX(0); // FIXME should NOT be hardcoded but rather set in constants (variable name CAN_ID)
        shooterHoodConfig = new TalonFXConfiguration();
        shooterHoodConfig.CurrentLimits
            .withStatorCurrentLimit(Constants.CURRENT_LIMIT)
            .withStatorCurrentLimitEnable(Constants.STATOR_CURRENT_LIMIT_ENABLED);
        shooterHoodConfig.MotorOutput
            .withInverted(Constants.MOTOR_INVERSION);
        shooterHoodConfig.Feedback.withSensorToMechanismRatio(Constants.MOTOR_ROTATIONS_TO_RADIANS);

        shooterHoodConfig.Slot0
            .withKP(PID.kP)
            .withKI(PID.kI)
            .withKD(PID.kD)
            .withKG(FeedForward.kG)
            .withKS(FeedForward.kS)
            .withKV(FeedForward.kV)
            .withKA(FeedForward.kA);

        shooterHoodMotor.getConfigurator().apply(shooterHoodConfig);
    }


    @Override
    public Angle getPosition() {
        return shooterHoodMotor.getPosition().getValue();
    }

    @Override
    public void resetPosition() {
        shooterHoodMotor.setPosition(Radians.of(0)); // ZERO should be a position in the enum in constants
        shooterHoodMotor.setControl(motionMagicVoltage.withPosition(Radians.of(0))); 
    }

    @Override
    public void setVoltage(Voltage voltage) {
        shooterHoodMotor.setControl(voltageOut.withOutput(
            MathUtil.clamp(voltage.in(Volts),-12,12)
        ));
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        return this.run(()->{ // FIXME you shouldn't need 'this' here
            shooterHoodMotor.setControl(motionMagicVoltage.withPosition(motionMagicVoltage.getPositionMeasure()));
        });
    }

    @Override
    public Command moveToPositionCommand(Supplier<POSITIONS> goalPositionSupplier) {
        return this.runOnce(()->{ // FIXME you shouldn't need 'this' here
            shooterHoodMotor.setControl(motionMagicVoltage.withPosition(goalPositionSupplier.get().value));
        }).andThen(moveToCurrentGoalCommand()).until(
            ()->Math.abs(getPosition().in(Radians)-motionMagicVoltage.Position)<= Constants.TOLERANCE // FIXME this doesn't *look* right but maybe I'm crazy. there has to be a way to set MotionMagic's tolerance and a boolean for when it's at the goal
        );
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Angle> goalPositionSupplier) {
        return this.runOnce(()->{ // FIXME you shouldn't need 'this' here
            shooterHoodMotor.setControl(motionMagicVoltage.withPosition(goalPositionSupplier.get()));
        }).andThen(moveToCurrentGoalCommand()).until(
            ()->Math.abs(getPosition().in(Radians)-motionMagicVoltage.Position)<= Constants.TOLERANCE // FIXME this doesn't *look* right but maybe I'm crazy. there has to be a way to set MotionMagic's tolerance and a boolean for when it's at the goal
        );
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Angle> delta) {
        Angle currentPosition = getPosition();
        return moveToArbitraryPositionCommand(()->currentPosition.plus(delta.get())); // FIXME for clarity, please just replace currentPosition with getPosition()
    }

    @Override
    public Command holdCurrentPositionCommand() {
        return this.runOnce(
            ()->shooterHoodMotor.setControl(motionMagicVoltage.withPosition(getPosition())
        )).andThen(moveToCurrentGoalCommand());
    }

    @Override
    public Command resetPositionCommand() {
        return this.runOnce(this::resetPosition); // FIXME you shouldn't need 'this' here
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return this.runEnd( // FIXME you shouldn't need 'this' here
            ()->setVoltage(Volts.of(speed.get()/12.0)), // FIXME should be multiplied by 12, NOT divided
            ()->setVoltage(Volts.of(0))
        );
    }

    @Override
    public Command coastMotorsCommand() {
        TalonFXConfiguration newConfig = shooterHoodConfig.clone();
        newConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        return this.runOnce(()->{
            shooterHoodMotor.getConfigurator().refresh(newConfig);
            shooterHoodMotor.getConfigurator().apply(newConfig);
        }).andThen(this.run(()->setVoltage(Volts.of(0))))
        .withInterruptBehavior(InterruptionBehavior.kCancelIncoming);
    }
}

// FIXME please generally add javadocs to every class, method, and variable EXCEPT those overriden from houndutil

// FIXME before submitting your PR please right click and select "Format Document"