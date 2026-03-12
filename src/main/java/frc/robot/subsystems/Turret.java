package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;

import java.util.function.Supplier;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DynamicMotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.EqualsUtil;
import com.techhounds.houndutil.houndlib.PositionTracker;
import com.techhounds.houndutil.houndlib.Utils;
import com.techhounds.houndutil.houndlib.subsystems.BasePivot;
import com.techhounds.houndutil.houndlog.SignalManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.subsystems.Turret.Constants.POSITION;

import static frc.robot.subsystems.Turret.Constants.*;

/** The rotating turret of the robot */
@LoggedObject
public class Turret extends SubsystemBase implements BasePivot<POSITION> {
    /** The unchanging variables of this mechanism */
    public static final class Constants {
        /** The set positions the turret */
        public static enum POSITION {
            ZERO(Degrees.of(-77.695313)),
            STOW(Degrees.of(-45.0)),
            MIN(Degrees.of(-270.0)),
            MAX(Degrees.of(180.0));

            public final Angle value;

            private POSITION(Angle value) {
                this.value = value;
            }
        }

        /** The gear ratio between the motor and the turret */
        public static final double GEAR_RATIO = 9.5 / 1.0;

        /** The CAN ID of the motor */
        public static final int CAN_ID = 8;
        /** The CAN bus the motor is on */
        public static final String CAN_BUS = "canivore";
        /** The current limit of the motor */
        public static final Current CURRENT_LIMIT = Amps.of(80);
        /** The direction the motor should spin with positive voltage */
        public static final InvertedValue INVERSION = InvertedValue.CounterClockwise_Positive;

        /** A representation of the motor's gearbox */
        public static final DCMotor MOTOR_GEARBOX_REPR = DCMotor.getKrakenX60Foc(1);
        /**
         * The combined mass of the moving parts, including the shooter and shooter hood
         */
        public static final Mass MASS = Pounds.of(8.107);
        /**
         * The distance from the edge of center of rotation to the furthest point on the
         * shooter
         */
        public static final Distance ARM_LENGTH = Meters.of(0.15);
        /** The acceptable distance from the goal position */
        public static final Angle TOLERANCE = Degrees.of(1);

        /** The S gain for the turret rotation */
        public static final double kS = RobotBase.isReal() ? 0.42 : 0.0;
        /** The V gain for the turret rotation */
        public static final double kV = RobotBase.isReal() ? 0.0 : 0.12;
        /** The A gain for the turret rotation */
        public static final double kA = RobotBase.isReal() ? 0.0 : 0.015;

        /** The P gain for the turret rotation */
        public static final double kP = RobotBase.isReal() ? 25.0 : 65.0;
        /** The I gain for the turret rotation */
        public static final double kI = RobotBase.isReal() ? 0.0 : 0.0;
        /** The D gain for the turret rotation */
        public static final double kD = RobotBase.isReal() ? 0.0 : 2.5;

        /** The cruise velocity for motion profiling */
        public static final AngularVelocity MAX_VELOCITY = DegreesPerSecond.of(360);
        /** The acceleration for motion profiling */
        public static final AngularAcceleration MAX_ACCELERATION = DegreesPerSecondPerSecond.of(10000);

        // // Vision Constants
        // // TODO
        // public static double v0 = 10.0;
        // public static double vx = 0.0;
        // public static double vz = 0.0;
        // public static double x1 = 5.0;
        // public static double z1 = 5.0;
    }

    /** The motor that drives the turret */
    @Log
    private final TalonFX motor;

    /** A signal containing the angle of the turret */
    private final StatusSignal<Angle> positionSignal;
    /** A signal containing the velocity of the turret */
    private final StatusSignal<AngularVelocity> velocitySignal;
    /** A signal containing the acceleration of the turret */
    private final StatusSignal<AngularAcceleration> accelerationSignal;
    /** A signal containing the applied voltage of the turret */
    private final StatusSignal<Voltage> voltageSignal;

    /** The System Identification (SysId) routine of the turret */
    private final SysIdRoutine sysIdRoutine;
    /** The mutable voltage used when running a SysId routine */
    private final MutVoltage sysIdAppliedVoltageMeasure = Volts.mutable(0);
    /** The mutable position used when running a SysId routine */
    private final MutAngle sysIdPositionMeasure = Rotations.mutable(0);
    /** The mutable velocity used when running a SysId routine */
    private final MutAngularVelocity sysIdVelocityMeasure = RotationsPerSecond.mutable(0);

    /** The position for the turret to target */
    @Log
    private Angle goalPosition = Radians.of(0.0);

    /** The controller to request a position */
    private final DynamicMotionMagicVoltage positionRequest = new DynamicMotionMagicVoltage(goalPosition, MAX_VELOCITY,
            MAX_ACCELERATION).withEnableFOC(true).withUseTimesync(true);
    /** The controller to set a voltage */
    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true).withUseTimesync(true);

    /** The simulation representation of the turret */
    private final SingleJointedArmSim sim = new SingleJointedArmSim(
            MOTOR_GEARBOX_REPR,
            GEAR_RATIO,
            SingleJointedArmSim.estimateMOI(ARM_LENGTH.in(Meters), MASS.in(Kilograms)),
            ARM_LENGTH.in(Meters),
            -999999,
            99999999,
            false,
            POSITION.ZERO.value.in(Radians));

    /** The tracker for each subsystem's position */
    private final PositionTracker positionTracker;

    private final Drivetrain drivetrain;

    /** Initialize the turret */
    public Turret(PositionTracker positionTracker, Drivetrain drivetrain) {
        motor = new TalonFX(CAN_ID, CAN_BUS);

        TalonFXConfiguration motorConfig = new TalonFXConfiguration();

        motorConfig.MotorOutput
                .withInverted(INVERSION)
                .withNeutralMode(NeutralModeValue.Brake);

        motorConfig.Feedback.withSensorToMechanismRatio(GEAR_RATIO);

        if (RobotBase.isReal()) {
            motorConfig.CurrentLimits
                    .withStatorCurrentLimit(CURRENT_LIMIT.in(Amps))
                    .withStatorCurrentLimitEnable(true);
        }

        motorConfig.Slot0.withKS(kS).withKV(kV).withKA(kA).withKP(kP).withKI(kI).withKD(kD);

        motor.getConfigurator().apply(motorConfig);

        positionSignal = motor.getPosition();
        velocitySignal = motor.getVelocity();
        accelerationSignal = motor.getAcceleration();
        voltageSignal = motor.getMotorVoltage();

        SignalManager.register(CAN_BUS, positionSignal, velocitySignal, accelerationSignal, voltageSignal);

        this.positionTracker = positionTracker;

        positionTracker.addPositionSupplier("turret", () -> getPosition().in(Radians));

        this.drivetrain = drivetrain;

        sysIdRoutine = new SysIdRoutine(
                new SysIdRoutine.Config(Volts.of(0.4).per(Second), Volts.of(2), Seconds.of(3),
                        (state) -> SignalLogger.writeString("state", state.toString())),
                new SysIdRoutine.Mechanism(
                        (Voltage volts) -> setVoltage(volts),
                        log -> {
                            log.motor("turret_motor")
                                    .voltage(sysIdAppliedVoltageMeasure.mut_replace(voltageSignal.getValueAsDouble(),
                                            Volts))
                                    .angularPosition(sysIdPositionMeasure.mut_replace(positionSignal.getValueAsDouble(),
                                            Rotations))
                                    .angularVelocity(sysIdVelocityMeasure.mut_replace(velocitySignal.getValueAsDouble(),
                                            RotationsPerSecond));
                        },
                        this));
    }

    /**
     * Turret formula don't worry about it
     */
    // public Angle getVisionTargetAngle() {
    // double v0 = v0;
    // double vx = vx;
    // double vz = vz;
    // double x1 = x1;
    // double z1 = z1;

    // double d2 = Math.pow(x1, 2) + Math.pow(z1, 2);
    // double d = Math.sqrt(d2);
    // double cross = (vx * z1) - (vz * x1);

    // double v_term = Math.pow(v0, 2) - (Math.pow(cross, 2) / d2);

    // // Safety check for imaginary numbers (target moving too fast)
    // if (v_term < 0)
    // return getPosition();

    // double v_mag = Math.sqrt(v_term);

    // double y = (v_mag * (z1 / d)) + ((cross * x1) / d2);
    // double x = (v_mag * (x1 / d)) - ((cross * z1) / d2);

    // return Radians.of(Math.atan2(y, x));
    // }

    // I AM WORRIED ABOUT IT

    /** Update simulation specific stuff */
    @Override
    public void simulationPeriodic() {
        sim.setInputVoltage(motor.getSimState().getMotorVoltage());
        sim.update(0.020);

        motor.getSimState().setRawRotorPosition(sim.getAngleRads() / (2 * Math.PI) * GEAR_RATIO);
        motor.getSimState().setRotorVelocity(sim.getVelocityRadPerSec() / (2 * Math.PI) * GEAR_RATIO);
    }

    @Log
    @Override
    public Angle getPosition() {
        // no refresh because SignalManager refreshes it every loop
        return positionSignal.getValue();
    }

    @Override
    public void resetPosition() {
        motor.setPosition(POSITION.ZERO.value);
    }

    @Override
    public void setVoltage(Voltage voltage) {
        motor.setControl(
                voltageRequest.withOutput(Utils.applySoftStops(Volts.of(MathUtil.clamp(voltage.in(Volts), -12, 12)),
                        getPosition(), POSITION.MIN.value, POSITION.MAX.value)));
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        return run(() -> {
            motor.setControl(positionRequest
                    .withPosition(Utils.applySoftStops(goalPosition, POSITION.MIN.value, POSITION.MAX.value)));
        }).withName("turret.moveToCurrentGoal");
    }

    @Override
    public Command moveToPositionCommand(Supplier<POSITION> goalPositionSupplier) {
        return runOnce(() -> {
            goalPosition = goalPositionSupplier.get().value;
        }).andThen(moveToCurrentGoalCommand()).until(this::atGoal).withName("turret.moveToPosition");
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Angle> goalPositionSupplier) {
        return runOnce(() -> {
            goalPosition = goalPositionSupplier.get();

        }).andThen(moveToCurrentGoalCommand()).until(this::atGoal).withName("turret.moveToArbitraryPosition");
    }

    // public Command trackVisionTargetCommand() {
    // return moveToArbitraryPositionCommand(this::getVisionTargetAngle);
    // }

    @Override
    public Command movePositionDeltaCommand(Supplier<Angle> delta) {
        return moveToArbitraryPositionCommand(() -> goalPosition.plus(delta.get()))
                .withName("turret.moveToPositionDelta");
    }

    @Override
    public Command holdCurrentPositionCommand() {
        return runOnce(() -> {
            goalPosition = getPosition();
        }).andThen(moveToCurrentGoalCommand()).withName("turret.holdCurrentPosition");
    }

    @Override
    public Command resetPositionCommand() {
        return runOnce(() -> {
            resetPosition();
        }).withName("turret.resetPosition");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(() -> setVoltage(Volts.of(speed.get() * 12.0)), () -> setVoltage(Volts.of(0)))
                .withName("turret.setOverridenSpeed");
    }

    @Override
    public Command coastMotorsCommand() {
        return runEnd(() -> {
            motor.stopMotor();
            motor.setNeutralMode(NeutralModeValue.Coast);
        }, () -> {
            motor.setNeutralMode(NeutralModeValue.Brake);

            goalPosition = getPosition();
        }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming).withName("turret.coastMotors");
    }

    /**
     * Determines the shortest path to a given angle by wrapping when shorter
     * 
     * @param currentAngle the current angle of the turret
     * @param goalAngle    the target angle of the turret
     * @return the wrapped angle
     */
    public Angle wrapRotation(Angle currentAngle, Angle goalAngle) {
        Angle positiveTarget = Degrees.of(goalAngle.in(Degrees) % 360.0);
        if (positiveTarget.in(Radians) < 0) {
            positiveTarget = positiveTarget.plus(Degrees.of(360.0));
        }
        Angle negativeTarget = positiveTarget.minus(Degrees.of(360.0));

        if (negativeTarget.in(Degrees) < POSITION.MIN.value.in(Degrees)) {
            return positiveTarget;
        } else if (positiveTarget.in(Degrees) > POSITION.MAX.value.in(Degrees)) {
            return negativeTarget;
        } else {
            return Math.abs(currentAngle.minus(negativeTarget).in(Degrees)) < Math
                    .abs(currentAngle.minus(positiveTarget).in(Degrees)) ? negativeTarget : positiveTarget;
        }
    }

    /**
     * Creates a command that makes the turret target a given pose on the field.
     * 
     * @param targetPose the pose to target
     * @return the command
     */
    public Command targetPoseCommand(Pose3d targetPose) {
        return moveToArbitraryPositionCommand(() -> {
            Translation2d absoluteTurretPose = getAbsolutePose().getTranslation().toTranslation2d();
            Translation2d targetPos = targetPose.getTranslation().toTranslation2d();

            Rotation2d targetDirection = targetPos.minus(absoluteTurretPose).getAngle();

            Rotation2d turretTarget = targetDirection.minus(drivetrain.swerve.getRotation());

            return wrapRotation(getAbsolutePose().getRotation().getMeasureAngle(), turretTarget.getMeasure());
        });
    }

    /**
     * A command to run the WPILib System Identification routine quasistatically in
     * the desired direction
     * 
     * @param direction the desired direction
     * @return the command
     */
    public Command sysIdQuasistaticCommand(SysIdRoutine.Direction direction) {
        return sysIdRoutine.quasistatic(direction).withName("turret.sysIdQuasistatic");
    }

    /**
     * A command to run the WPILib System Identification routine dynamically in the
     * desired direction
     * 
     * @param direction the desired direction
     * @return the command
     */
    public Command sysIdDynamicCommand(SysIdRoutine.Direction direction) {
        return sysIdRoutine.dynamic(direction).withName("turret.sysIdDynamic");
    }

    /**
     * A method to return whether the turret is at its target position
     * 
     * @return true if yes, false otherwise
     */
    @Log
    public boolean atGoal() {
        return EqualsUtil.epsilonEquals(getPosition(), goalPosition, TOLERANCE);
    }

    /**
     * Get the pose of the turret
     * 
     * @return the pose
     */
    @Log(groups = "components")
    public Pose3d getComponentPose() {
        return new Pose3d(-0.15439183211053, 0.12445935779643, 0.32385,
                new Rotation3d(Radians.zero(), Radians.zero(), getPosition()));
    }

    /**
     * Get the absolute pose of the turret on the field (drivetrain pose + turret
     * pose)
     * 
     * @return the pose of the turret
     */
    @Log
    public Pose3d getAbsolutePose() {
        Pose3d drivetrainPose = new Pose3d(drivetrain.swerve.getPose());
        return drivetrainPose.plus(new Transform3d(
                getComponentPose().getTranslation(),
                getComponentPose().getRotation()));
    }
}