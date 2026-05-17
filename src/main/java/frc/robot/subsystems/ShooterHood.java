package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.ShooterHood.Constants.*;

import java.util.function.Supplier;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DynamicMotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.HoundConstants;
import com.techhounds.houndutil.houndlib.Utils;
import com.techhounds.houndutil.houndlib.subsystems.BasePivot;
import com.techhounds.houndutil.houndlog.SignalManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;
import com.techhounds.houndutil.houndlog.loggers.TunableDouble;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.interpolation.InterpolatingTreeMap;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.subsystems.ShooterHood.Constants.POSITION;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;

/** The adjusting hood of the robot's shooter. */
@LoggedObject
public class ShooterHood extends SubsystemBase implements BasePivot<POSITION> {
    /** The unchanging variables of this mechanism. */
    public static final class Constants {
        /** The set positions of the hood. */
        public static enum POSITION {
            MIN(Degrees.of(14.0)),
            ZERO(MIN.value),
            MAX(Degrees.of(45.0)),
            STOW(MIN.value);

            public final Angle value;

            private POSITION(Angle value) {
                this.value = value;
            }
        }

        /** The CAN ID of the motor. */
        public static final int CAN_ID = 16;
        /** The CAN bus the motor is on. */
        public static final String CAN_BUS = "canivore";

        /** The current limit of the motor. */
        public static final Current CURRENT_LIMIT = Amps.of(80);

        /** The gear ratio between the motor and the hood. */
        public static final double GEAR_RATIO = 49.0 / 4.0;
        /** The direction the motor should spin with positive voltage. */
        public static final InvertedValue INVERSION = InvertedValue.CounterClockwise_Positive;

        /** The G gain for the hood adjusting. */
        public static final double kG = RobotBase.isReal() ? 0.3 : 0.175; // 0.43
        /** The S gain for the hood adjusting. */
        public static final double kS = RobotBase.isReal() ? 0.0 : 0.05;
        /** The V gain for the hood adjusting. */
        public static final double kV = RobotBase.isReal() ? 0.0 : 1.2;
        /** The A gain for the hood adjusting. */
        public static final double kA = RobotBase.isReal() ? 0.0 : 0.08;

        /** The P gain for the hood adjusting. */
        public static final double kP = RobotBase.isReal() ? 180.0 * 5.0 : 0.08;
        /** The I gain for the hood adjusting. */
        public static final double kI = RobotBase.isReal() ? 0.0 : 0.0;
        /** The D gain for the hood adjusting. */
        public static final double kD = RobotBase.isReal() ? 0.002 : 1.0;

        /** The acceptable distance from the goal position. */
        public static final Angle TOLERANCE = Degrees.of(0.5);
        /** The cruise velocity for motion profiling. */
        public static final AngularVelocity MAX_VELOCITY = DegreesPerSecond.of(360);
        /** The acceleration for motion profiling. */
        public static final AngularAcceleration MAX_ACCELERATION = DegreesPerSecondPerSecond.of(1080);

        /** The distance of the end of the hood from the pivot. */
        public static final Distance ARM_LENGTH = Meters.of(.2);
        /** The combined mass of the moving parts. */
        public static final Mass MASS = Pounds.of(2.0);
        /** A representation of the motor's gearbox. */
        public static final DCMotor MOTOR_GEARBOX_REPR = DCMotor.getKrakenX44Foc(1);

        /** The look up table for the hood angle at a given distance from the hub. */
        public static final InterpolatingTreeMap<Distance, Angle> HUB_DISTANCE_TO_HOOD_ANGLE = new InterpolatingTreeMap<>(
                (a, b, query) -> MathUtil.inverseInterpolate(a.in(Meters), b.in(Meters), query.in(Meters)),
                (a, b, t) -> Radians.of(MathUtil.interpolate(a.in(Radians), b.in(Radians), t)));
        static {
            // Tested
            HUB_DISTANCE_TO_HOOD_ANGLE.put(Feet.of(5.0), POSITION.STOW.value);
            HUB_DISTANCE_TO_HOOD_ANGLE.put(Feet.of(6.3), POSITION.STOW.value);
            HUB_DISTANCE_TO_HOOD_ANGLE.put(Feet.of(7.1), POSITION.STOW.value);
            HUB_DISTANCE_TO_HOOD_ANGLE.put(Feet.of(8.2), POSITION.STOW.value);
            HUB_DISTANCE_TO_HOOD_ANGLE.put(Feet.of(9.3), Degrees.of(20.0));
            HUB_DISTANCE_TO_HOOD_ANGLE.put(Feet.of(10.4), Degrees.of(25.0));
            HUB_DISTANCE_TO_HOOD_ANGLE.put(Feet.of(11.25), Degrees.of(28.5));
            HUB_DISTANCE_TO_HOOD_ANGLE.put(Feet.of(12.3), Degrees.of(29.0));
            HUB_DISTANCE_TO_HOOD_ANGLE.put(Feet.of(13.7), Degrees.of(32.5));
            HUB_DISTANCE_TO_HOOD_ANGLE.put(Feet.of(14.7), Degrees.of(32.5));
            HUB_DISTANCE_TO_HOOD_ANGLE.put(Feet.of(15.8), Degrees.of(32.5));
            HUB_DISTANCE_TO_HOOD_ANGLE.put(Feet.of(16.75), Degrees.of(37.5));
            HUB_DISTANCE_TO_HOOD_ANGLE.put(Feet.of(17.45), Degrees.of(40.0));
            // Theoretical
            HUB_DISTANCE_TO_HOOD_ANGLE.put(Feet.of(19.0), Degrees.of(40.0));
            HUB_DISTANCE_TO_HOOD_ANGLE.put(Feet.of(20.0), Degrees.of(42.0));
            HUB_DISTANCE_TO_HOOD_ANGLE.put(Feet.of(22.0), Degrees.of(43.0));
            HUB_DISTANCE_TO_HOOD_ANGLE.put(Feet.of(24.0), Degrees.of(44.0));
            HUB_DISTANCE_TO_HOOD_ANGLE.put(Feet.of(28.0), Degrees.of(45.0));
            HUB_DISTANCE_TO_HOOD_ANGLE.put(Feet.of(30.0), Degrees.of(45.0));
        }

        /**
         * The look up table for the hood angle at a given distance from the targeted
         * passing location
         */
        public static final InterpolatingTreeMap<Distance, Angle> PASSING_DISTANCE_TO_HOOD_ANGLE = new InterpolatingTreeMap<>(
                (a, b, query) -> MathUtil.inverseInterpolate(a.in(Meters), b.in(Meters), query.in(Meters)),
                (a, b, t) -> Radians.of(MathUtil.interpolate(a.in(Radians), b.in(Radians), t)));
        static {
            // Tested
            PASSING_DISTANCE_TO_HOOD_ANGLE.put(Feet.of(0.0), Degrees.of(45.0));
            PASSING_DISTANCE_TO_HOOD_ANGLE.put(Feet.of(1000.0), Degrees.of(45.0));
        }
    }

    /** A tunable used to test angles without redeploying. */
    public static TunableDouble shooterHoodTestingAngleDegrees = new TunableDouble("shooterHoodTestingAngleDegrees",
            ShooterHood.Constants.POSITION.ZERO.value.in(Degrees));

    /** The motor that drives the hood. */
    @Log
    private final TalonFX motor;

    /** The position for the hood to target. */
    @Log
    private Angle goalPosition = POSITION.ZERO.value;

    /** The controller to request a position. */
    @Log
    private final DynamicMotionMagicVoltage positionRequest = new DynamicMotionMagicVoltage(goalPosition, MAX_VELOCITY,
            MAX_ACCELERATION).withEnableFOC(true).withUseTimesync(true);
    /** The controller to set a voltage. */
    @Log
    private final VoltageOut voltageRequest = new VoltageOut(0.0).withEnableFOC(true).withUseTimesync(true);
    /** The controller to request neutral output */
    private final NeutralOut stopRequest = new NeutralOut();

    /** A signal containing the angle of the hood. */
    private final StatusSignal<Angle> positionSignal;
    /** A signal containing the velocity of the hood. */
    private final StatusSignal<AngularVelocity> velocitySignal;
    /** A signal containing the acceleration of the hood. */
    private final StatusSignal<AngularAcceleration> accelerationSignal;
    /** A signal containing the applied voltage of the hood. */
    private final StatusSignal<Voltage> voltageSignal;

    /** The System Identification (SysId) routine of the hood. */
    private final SysIdRoutine sysIdRoutine;
    /** The mutable voltage used when running a SysId routine. */
    private final MutVoltage sysIdAppliedVoltageMeasure = Volts.mutable(0);
    /** The mutable position used when running a SysId routine. */
    private final MutAngle sysIdPositionMeasure = Rotations.mutable(0);
    /** The mutable velocity used when running a SysId routine. */
    private final MutAngularVelocity sysIdVelocityMeasure = RotationsPerSecond.mutable(0);

    /** The simulation representation of the hood. */
    private final SingleJointedArmSim sim = new SingleJointedArmSim(
            MOTOR_GEARBOX_REPR,
            GEAR_RATIO,
            SingleJointedArmSim.estimateMOI(ARM_LENGTH.in(Meters), MASS.in(Kilograms)),
            ARM_LENGTH.in(Meters),
            POSITION.MIN.value.in(Radians),
            POSITION.MAX.value.in(Radians),
            true,
            POSITION.ZERO.value.in(Radians));

    private final Turret turret;

    /** Whether the hood has reached its goal position. */
    public final Trigger isAtGoal;
    /** Whether the hood is at stow. */
    public final Trigger isStowed;

    /** Whether the subsystem has been zeroed. Always true in sim. */
    private boolean initialized = RobotBase.isSimulation();

    /** Initialize the shooter hood. */
    public ShooterHood(Turret turret) {
        motor = new TalonFX(CAN_ID, CAN_BUS);
        TalonFXConfiguration motorConfig = new TalonFXConfiguration();

        if (RobotBase.isReal()) {
            motorConfig.CurrentLimits
                    .withStatorCurrentLimit(CURRENT_LIMIT)
                    .withStatorCurrentLimitEnable(true);
        }
        motorConfig.Feedback.withSensorToMechanismRatio(GEAR_RATIO);
        motorConfig.MotorOutput
                .withInverted(INVERSION)
                .withNeutralMode(NeutralModeValue.Brake);
        motorConfig.Slot0.withKP(kP).withKI(kI).withKD(kD).withKG(kG).withKS(kS).withKV(kV).withKA(kA)
                .withGravityType(GravityTypeValue.Arm_Cosine);

        motor.getConfigurator().apply(motorConfig);

        positionSignal = motor.getPosition();
        velocitySignal = motor.getVelocity();
        accelerationSignal = motor.getAcceleration();
        voltageSignal = motor.getMotorVoltage();

        SignalManager.register(CAN_BUS, positionSignal, velocitySignal, accelerationSignal, voltageSignal);

        this.turret = turret;

        sysIdRoutine = new SysIdRoutine(
                new SysIdRoutine.Config(Volts.of(.16).per(Second), Volts.of(.5), Seconds.of(4),
                        (state) -> SignalLogger.writeString("state", state.toString())),
                new SysIdRoutine.Mechanism(
                        (Voltage volts) -> setVoltage(volts),
                        log -> {
                            log.motor("shooterHood_motor")
                                    .voltage(sysIdAppliedVoltageMeasure.mut_replace(voltageSignal.getValueAsDouble(),
                                            Volts))
                                    .angularPosition(sysIdPositionMeasure.mut_replace(positionSignal.getValueAsDouble(),
                                            Rotations))
                                    .angularVelocity(sysIdVelocityMeasure.mut_replace(velocitySignal.getValueAsDouble(),
                                            RotationsPerSecond));
                        },
                        this));

        isAtGoal = new Trigger(() -> atGoal());

        isStowed = new Trigger(() -> getPosition().isNear(POSITION.STOW.value, TOLERANCE));

        setDefaultCommand(moveToPositionCommand(() -> POSITION.STOW));
    }

    /** Update simulation specific stuff. */
    @Override
    public void simulationPeriodic() {
        sim.setInputVoltage(motor.getSimState().getMotorVoltage());
        sim.update(HoundConstants.LOOP_TIME.in(Seconds));

        motor.getSimState().setRawRotorPosition(sim.getAngleRads() / (2 * Math.PI) * GEAR_RATIO);
        motor.getSimState().setRotorVelocity(sim.getVelocityRadPerSec() / (2 * Math.PI) * GEAR_RATIO);
    }

    @Log
    @Override
    public Angle getPosition() {
        return positionSignal.getValue();
    }

    @Override
    public void resetPosition() {
        motor.setPosition((POSITION.ZERO.value));

        initialized = true;
    }

    @Override
    public void setVoltage(Voltage voltage) {
        if (initialized) {
            motor.setControl(
                    voltageRequest.withOutput(Utils.applySoftStops(Volts.of(MathUtil.clamp(voltage.in(Volts), -12, 12)),
                            getPosition(), POSITION.MIN.value, POSITION.MAX.value)));
        } else {
            motor.setControl(stopRequest);
        }
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        return run(() -> {
            if (initialized) {
                motor.setControl(positionRequest
                        .withPosition(Utils.applySoftStops(goalPosition, POSITION.MIN.value, POSITION.MAX.value)));
            } else {
                motor.setControl(stopRequest);
            }
        }).withName("shooterHood.moveToCurrentGoal");
    }

    @Override
    public Command moveToPositionCommand(Supplier<POSITION> goalPositionSupplier) {
        return Commands.runOnce(() -> {
            goalPosition = goalPositionSupplier.get().value;
        }).andThen(moveToCurrentGoalCommand()).until(this::atGoal).withName("shooterHood.moveToPosition");
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Angle> goalPositionSupplier) {
        return Commands.runOnce(() -> {
            goalPosition = goalPositionSupplier.get();
        }).andThen(moveToCurrentGoalCommand()).until(this::atGoal).withName("shooterHood.moveToArbitraryPosition");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Angle> delta) {
        return moveToArbitraryPositionCommand(() -> goalPosition.plus(delta.get()))
                .withName("shooterHood.moveToPositionDelta");
    }

    @Override
    public Command holdCurrentPositionCommand() {
        return Commands.runOnce(() -> {
            goalPosition = getPosition();
        }).andThen(moveToCurrentGoalCommand()).withName("shooterHood.holdCurrentPosition");
    }

    @Override
    public Command resetPositionCommand() {
        return runOnce(() -> resetPosition()).withName("shooterHood.resetPosition");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(
                () -> setVoltage(Volts.of(speed.get() * 12.0)),
                () -> setVoltage(Volts.zero())).withName("shooterHood.setOverridenSpeed");
    }

    @Override
    public Command coastMotorsCommand() {
        return startEnd(() -> {
            motor.stopMotor();
            motor.setNeutralMode(NeutralModeValue.Coast);
        }, () -> {
            motor.setNeutralMode(NeutralModeValue.Brake);

            goalPosition = getPosition();
        }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming).withName("shooterHood.coastMotors");
    }

    /**
     * Creates a command that has the hood move to target the hub from a given
     * distance.
     * 
     * @param distanceSupplier a supplier of the distance
     * @return the command
     */
    public Command targetHubCommand(Supplier<Distance> distanceSupplier) {
        return Commands.run(() -> {
            goalPosition = HUB_DISTANCE_TO_HOOD_ANGLE.get(distanceSupplier.get());
        }).alongWith(moveToCurrentGoalCommand()).withName("shooterHood.targetHub");
    }

    /**
     * Creates a command that has the hood move to target passing from a given
     * distance.
     * 
     * @param distanceSupplier a supplier of the distance
     * @return the command
     */
    public Command targetPassingCommand(Supplier<Distance> distanceSupplier) {
        return Commands.run(() -> {
            goalPosition = PASSING_DISTANCE_TO_HOOD_ANGLE.get(distanceSupplier.get());
        }).alongWith(moveToCurrentGoalCommand()).withName("shooterHood.targetPassing");
    }

    /**
     * A command to run the WPILib System Identification routine quasistatically in
     * the desired direction.
     * 
     * @param direction the desired direction
     * @return the command
     */
    public Command sysIdQuasistaticCommand(SysIdRoutine.Direction direction) {
        return sysIdRoutine.quasistatic(direction).withName("shooterHood.sysIdQuasistatic");
    }

    /**
     * A command to run the WPILib System Identification routine dynamically in the
     * desired direction.
     * 
     * @param direction the desired direction
     * @return the command
     */
    public Command sysIdDynamicCommand(SysIdRoutine.Direction direction) {
        return sysIdRoutine.dynamic(direction).withName("shooterHood.sysIdDynamic");
    }

    /**
     * Get whether the hood is at its target position.
     * 
     * @return true if yes, false otherwise
     */
    @Log
    public boolean atGoal() {
        return getPosition().isNear(goalPosition, TOLERANCE);
    }

    /**
     * Get the pose of the hood.
     * 
     * @return the pose
     */
    @Log(groups = "components")
    public Pose3d getComponentPose() {
        return turret.getComponentPose().transformBy(new Transform3d(0.10936124320449, 0.0, 0.11448387412632,
                new Rotation3d(Radians.zero(), getPosition(), Radians.zero())));
    }

    /**
     * Get whether the hood has been zeroed.
     * 
     * @return true if yes, false otherwise
     */
    public boolean getInitialized() {
        return initialized;
    }
}