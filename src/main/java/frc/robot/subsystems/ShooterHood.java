package frc.robot.subsystems;
import static edu.wpi.first.units.Units.Amps;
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
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.ShooterHood.Constants.FeedForward;
import frc.robot.subsystems.ShooterHood.Constants.PID;
import frc.robot.subsystems.ShooterHood.Constants.POSITIONS;

public class ShooterHood extends SubsystemBase implements BasePivot<POSITIONS>{
    public static final class Constants {
        public static final Current CURRENT_LIMIT = Amps.of(40); // FIXME should be Current, not double
        public static final double GEAR_RATIO = 1.0;
        public static final double ENCODER_ROTATIONS_TO_RADIANS = GEAR_RATIO * 2 * Math.PI; // FIXME rename ENCODER_ROTATIONS_TO_RADIANS
        public static final InvertedValue INVERSION = InvertedValue.Clockwise_Positive; // FIXME rename INVERSION
        private static final Angle TOLERANCE = Radians.of(0.0); // FIXME should be Angle, not double
        private static final int CAN_ID = 0;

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
            ZERO_POSITION(Radians.of(0.0)),
            FINAL_POSITION(Radians.of(Math.PI/2));

            public final Angle value;
            private POSITIONS(Angle value){
                this.value=value;
            }
        }
        
    }

    private final TalonFX Motor; // FIXME only one motor so rename motor
    private final TalonFXConfiguration shooterHoodConfig; // FIXME only one motor so rename motorConfig

    private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0).withEnableFOC(true); // FIXME rename positionRequest
    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true); // FIXME rename voltageRequest

    public ShooterHood(){
        Motor = new TalonFX(Constants.CAN_ID); // FIXME should NOT be hardcoded but rather set in constants (variable name CAN_ID)
        shooterHoodConfig = new TalonFXConfiguration();
        shooterHoodConfig.CurrentLimits
            .withStatorCurrentLimit(Constants.CURRENT_LIMIT)
            .withStatorCurrentLimitEnable(true);
        shooterHoodConfig.MotorOutput
            .withInverted(Constants.INVERSION);
        shooterHoodConfig.Feedback.withSensorToMechanismRatio(Constants.ENCODER_ROTATIONS_TO_RADIANS);

        shooterHoodConfig.Slot0
            .withKP(PID.kP)
            .withKI(PID.kI)
            .withKD(PID.kD)
            .withKG(FeedForward.kG)
            .withKS(FeedForward.kS)
            .withKV(FeedForward.kV)
            .withKA(FeedForward.kA);

        Motor.getConfigurator().apply(shooterHoodConfig);
    }


    @Override
    public Angle getPosition() {
        return Motor.getPosition().getValue();
    }

    @Override
    public void resetPosition() {
        Motor.setPosition((Constants.POSITIONS.ZERO_POSITION.value)); // ZERO should be a position in the enum in constants
        Motor.setControl(positionRequest.withPosition(Radians.of(0))); 
    }

    @Override
    public void setVoltage(Voltage voltage) {
        Motor.setControl(voltageRequest.withOutput(
            MathUtil.clamp(voltage.in(Volts),-12,12)
        ));
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        return run(()->{ // FIXME you shouldn't need 'this' here
            Motor.setControl(positionRequest.withPosition(positionRequest.getPositionMeasure()));
        });
    }

    @Override
    public Command moveToPositionCommand(Supplier<POSITIONS> goalPositionSupplier) {
        return this.runOnce(()->{ // FIXME you shouldn't need 'this' here
            Motor.setControl(positionRequest.withPosition(goalPositionSupplier.get().value));
        }).andThen(moveToCurrentGoalCommand()).until(
            ()->Math.abs(getPosition().in(Radians)-positionRequest.Position)<= Constants.TOLERANCE.in(Radians) // FIXME this doesn't *look* right but maybe I'm crazy. there has to be a way to set MotionMagic's tolerance and a boolean for when it's at the goal
        );
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Angle> goalPositionSupplier) {
        return this.runOnce(()->{ // FIXME you shouldn't need 'this' here
            Motor.setControl(positionRequest.withPosition(goalPositionSupplier.get()));
        }).andThen(moveToCurrentGoalCommand()).until(
            ()->Math.abs(getPosition().in(Radians)-positionRequest.Position)<= Constants.TOLERANCE.in(Radians) // FIXME this doesn't *look* right but maybe I'm crazy. there has to be a way to set MotionMagic's tolerance and a boolean for when it's at the goal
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
            ()->Motor.setControl(positionRequest.withPosition(getPosition())
        )).andThen(moveToCurrentGoalCommand());
    }

    @Override
    public Command resetPositionCommand() {
        return this.runOnce(this::resetPosition); // FIXME you shouldn't need 'this' here
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd( // FIXME you shouldn't need 'this' here
            ()->setVoltage(Volts.of(speed.get()*12.0)), // FIXME should be multiplied by 12, NOT divided
            ()->setVoltage(Volts.of(0))
        );
    }

    @Override
    public Command coastMotorsCommand() {
        TalonFXConfiguration newConfig = shooterHoodConfig.clone();
        newConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        return this.runOnce(()->{
            Motor.getConfigurator().refresh(newConfig);
            Motor.getConfigurator().apply(newConfig);
        }).andThen(this.run(()->setVoltage(Volts.of(0))))
        .withInterruptBehavior(InterruptionBehavior.kCancelIncoming);
    }
}

// FIXME please generally add javadocs to every class, method, and variable EXCEPT those overriden from houndutil

// FIXME before submitting your PR please right click and select "Format Document"