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
import com.techhounds.houndutil.houndlib.EqualsUtil;
import com.techhounds.houndutil.houndlib.subsystems.BaseLinearMechanism;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import frc.robot.subsystems.ClimbOutside.Constants.Positions;

public class ClimbOutside extends SubsystemBase implements BaseLinearMechanism<Positions> {
    public static class Constants {
        public static final double CURRENT_LIMIT = 40;
        public static final double GEAR_RATIO = 1.0;
        public static final Distance DRUM_RADIUS = Meters.of(0);
        public static final double ENCODER_ROTATIONS_TO_METERS = GEAR_RATIO * 2 * Math.PI * DRUM_RADIUS.in(Meters);
        public static final InvertedValue INVERSION = InvertedValue.Clockwise_Positive;
        public static final Distance TOLERANCE = Meters.of(0.05);
        public static final int CAN_ID = 0;

        public static final double kP = 0.0;
        public static final double kI = 0.0;
        public static final double kD = 0.0;

        public static final double kG = 0.0;
        public static final double kS = 0.0;
        public static final double kV = 0.0;
        public static final double kA = 0.0;

        public enum Positions {
            ZERO(0.0),
            LOW(0.0),
            HIGH(1.0);

            private double value;

            Positions(double value) {
                this.value = value;
            }
        }
    }

    private final TalonFX motor;

    private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0).withEnableFOC(true);
    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);

    public ClimbOutside() {

        motor = new TalonFX(Constants.CAN_ID);
        TalonFXConfiguration motorConfig;
        motorConfig = new TalonFXConfiguration();
        motorConfig.CurrentLimits
                .withStatorCurrentLimit(Constants.CURRENT_LIMIT)
                .withStatorCurrentLimitEnable(true);
        motorConfig.MotorOutput
                .withInverted(Constants.INVERSION);
        motorConfig.Feedback.withSensorToMechanismRatio(Constants.ENCODER_ROTATIONS_TO_METERS);

        motorConfig.Slot0
                .withKP(Constants.kP)
                .withKI(Constants.kI)
                .withKD(Constants.kD)
                .withKG(Constants.kG)
                .withKS(Constants.kS)
                .withKV(Constants.kV)
                .withKA(Constants.kA);

        motor.getConfigurator().apply(motorConfig);

    }

    @Override
    public Distance getPosition() {
        return Meters.of(motor.getPosition().getValueAsDouble());
    }

    @Override
    public void resetPosition() {
        motor.setPosition(Positions.ZERO.value);
    }

    @Override
    public void setVoltage(Voltage voltage) {
        motor.setControl(voltageRequest.withOutput(
                MathUtil.clamp(voltage.in(Volts), -12, 12)));
    }

    /**
     * Creates a command that runs the motor at a set voltage
     * 
     * @param voltage Voltage to run the motor at
     * @return A command that runs the motor at the provided voltage
     */
    public Command setVoltageCommand(Voltage voltage) {
        return this.runOnce(() -> setVoltage(voltage)).withName("climbOutside.setVoltageCommand");
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        return run(() -> {
            motor.setControl(positionRequest);
        }).withName("climbOutside.moveToCurrentGoalCommand");
    }

    @Override
    public Command moveToPositionCommand(Supplier<Constants.Positions> goalPositionSupplier) {
        return runOnce(() -> {
            motor.setControl(positionRequest.withPosition(goalPositionSupplier.get().value));
        }).andThen(moveToCurrentGoalCommand()).until(
                () -> EqualsUtil.epsilonEquals(getPosition().in(Meters), positionRequest.Position,
                        Constants.TOLERANCE.in(Meters)))
                .withName("climbOutside.moveToPositionCommand"); // FIXME camelcase climbOutside
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Distance> goalPositionSupplier) {
        return runOnce(() -> {
            motor.setControl(positionRequest.withPosition(goalPositionSupplier.get().in(Meters)));
        }).andThen(moveToCurrentGoalCommand()).until(
                () -> EqualsUtil.epsilonEquals(getPosition().in(Meters), positionRequest.Position,
                        Constants.TOLERANCE.in(Meters)))
                .withName("climbOutside.moveToArbitraryPositionCommand");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Distance> delta) {
        Distance startPos = Meters.of(positionRequest.Position);
        return moveToArbitraryPositionCommand(() -> startPos.plus(delta.get()))
                .withName("climbOutside.movePositionDeltaCommand");
    }

    @Override
    public Command holdCurrentPositionCommand() {
        return runOnce(
                () -> motor.setControl(positionRequest.withPosition(getPosition().in(Meters))))
                .andThen(moveToCurrentGoalCommand()).withName("climbOutside.holdCurrentPositionCommand");
    }

    @Override
    public Command resetPositionCommand() {
        return runOnce(this::resetPosition).withName("climbOutside.resetPositionCommand");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(
                () -> setVoltage(Volts.of(speed.get() / 12.0)),
                () -> setVoltage(Volts.of(0))).withName("climbOutside.setOverridenSpeedCommand");
    }

    @Override
    public Command coastMotorsCommand() {
        return runOnce(() -> {
            motor.setNeutralMode(NeutralModeValue.Coast);
        }).andThen(setVoltageCommand(Volts.of(0)).repeatedly())
                .withInterruptBehavior(InterruptionBehavior.kCancelIncoming)
                .withName("climbOutside.coastMotorsCommand");
    }

}

// FIXME please generally add javadocs to every class, method, and variable
// EXCEPT those overriden from houndutil

// FIXME before submitting your PR please right click and select "Format
// Document"