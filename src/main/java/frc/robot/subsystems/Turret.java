package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.Turret.Constants.*;

import java.util.function.Supplier;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DynamicMotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.HoundConstants;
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
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.subsystems.Turret.Constants.POSITION;

/** The rotating turret of the robot. */
@LoggedObject
public class Turret extends SubsystemBase implements BasePivot<POSITION> {
    /** The unchanging variables of this mechanism. */
    public static final class Constants {
        /** The set positions the turret. */
        public static enum POSITION {
            ZERO(Degrees.of(0.0)),
            STOW(Degrees.of(-45.0)),
            MIN(Degrees.of(-200.0)),
            MAX(Degrees.of(200.0));

            public final Angle value;

            private POSITION(Angle value) {
                this.value = value;
            }
        }

        /** The CAN ID of the motor. */
        public static final int CAN_ID = 23;
        /** The CAN bus the motor is on. */
        public static final String CAN_BUS = "canivore";

        /** The current limit of the motor. */
        public static final Current CURRENT_LIMIT = Amps.of(80);

        /** The gear ratio between the motor and the turret. */
        public static final double GEAR_RATIO = 54.0 / 1.0;
        /** The direction the motor should spin with positive voltage. */
        public static final InvertedValue INVERSION = InvertedValue.Clockwise_Positive;

        /** The S gain for the turret rotation. */
        public static final double kS = RobotBase.isReal() ? 0.25 : 0.0;
        /** The V gain for the turret rotation. */
        public static final double kV = RobotBase.isReal() ? 0.09 : 0.12;
        /** The A gain for the turret rotation. */
        public static final double kA = RobotBase.isReal() ? 0.012 : 0.015;

        /** The P gain for the turret rotation. */
        public static final double kP = RobotBase.isReal() ? 120.0 : 65.0;
        /** The I gain for the turret rotation. */
        public static final double kI = RobotBase.isReal() ? 0.0 : 0.0;
        /** The D gain for the turret rotation. */
        public static final double kD = RobotBase.isReal() ? 0.1 : 2.5;

        /** How aggressively rotation should compensate for drivetrain velocity. */
        public static final double kAngularVelocityCompensation = GEAR_RATIO * -kV * 4.0;

        /** The acceptable distance from the goal position. */
        public static final Angle TOLERANCE = Degrees.of(7.5);
        /** The cruise velocity for motion profiling. */
        public static final AngularVelocity MAX_VELOCITY = RotationsPerSecond.of(2.66);
        /** The acceleration for motion profiling. */
        public static final AngularAcceleration MAX_ACCELERATION = DegreesPerSecondPerSecond.of(Double.MAX_VALUE);

        /**
         * The distance from the edge of center of rotation to the furthest point on the
         * shooter.
         */
        public static final Distance ARM_LENGTH = Meters.of(0.15);
        /**
         * The combined mass of the moving parts, including the shooter and shooter
         * hood.
         */
        public static final Mass MASS = Pounds.of(8.107);
        /** A representation of the motor's gearbox. */
        public static final DCMotor MOTOR_GEARBOX_REPR = DCMotor.getKrakenX60Foc(1);
    }

    /** The motor that drives the turret. */
    @Log
    private final TalonFX motor;

    /** A signal containing the angle of the turret. */
    private final StatusSignal<Angle> positionSignal;
    /** A signal containing the velocity of the turret. */
    private final StatusSignal<AngularVelocity> velocitySignal;
    /** A signal containing the acceleration of the turret. */
    private final StatusSignal<AngularAcceleration> accelerationSignal;
    /** A signal containing the applied voltage of the turret. */
    private final StatusSignal<Voltage> voltageSignal;

    /** The System Identification (SysId) routine of the turret. */
    private final SysIdRoutine sysIdRoutine;
    /** The mutable voltage used when running a SysId routine. */
    private final MutVoltage sysIdAppliedVoltageMeasure = Volts.mutable(0);
    /** The mutable position used when running a SysId routine. */
    private final MutAngle sysIdPositionMeasure = Rotations.mutable(0);
    /** The mutable velocity used when running a SysId routine. */
    private final MutAngularVelocity sysIdVelocityMeasure = RotationsPerSecond.mutable(0);

    /** The position for the turret to target. */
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

    /** The simulation representation of the turret. */
    private final SingleJointedArmSim sim = new SingleJointedArmSim(
            MOTOR_GEARBOX_REPR,
            GEAR_RATIO,
            SingleJointedArmSim.estimateMOI(ARM_LENGTH.in(Meters), MASS.in(Kilograms)),
            ARM_LENGTH.in(Meters),
            -Double.MAX_VALUE, // to test wrapping
            Double.MAX_VALUE,
            false,
            POSITION.ZERO.value.in(Radians));

    private final Drivetrain drivetrain;

    /** Whether the turret has reached its goal position. */
    public final Trigger isAtGoal;

    /** Whether the subsystem has been zeroed. Always true in sim. */
    private boolean initialized = RobotBase.isSimulation();

    /** Initialize the turret. */
    public Turret(Drivetrain drivetrain) {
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
        motorConfig.Slot0.withKS(kS).withKV(kV).withKA(kA).withKP(kP).withKI(kI).withKD(kD);

        motor.getConfigurator().apply(motorConfig);

        positionSignal = motor.getPosition();
        velocitySignal = motor.getVelocity();
        accelerationSignal = motor.getAcceleration();
        voltageSignal = motor.getMotorVoltage();

        SignalManager.register(CAN_BUS, positionSignal, velocitySignal, accelerationSignal, voltageSignal);

        this.drivetrain = drivetrain;

        sysIdRoutine = new SysIdRoutine(
                new SysIdRoutine.Config(Volts.of(0.4).per(Second), Volts.of(2), Seconds.of(3),
                        null),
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

        isAtGoal = new Trigger(() -> atGoal());

        // setDefaultCommand(moveToCurrentGoalCommand());
        setDefaultCommand(holdCurrentPositionCommand());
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
        // no refresh because SignalManager refreshes it every loop
        return positionSignal.getValue();
    }

    @Override
    public void resetPosition() {
        motor.setPosition(POSITION.ZERO.value);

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
                        // .withFeedForward(RadiansPerSecond.of(drivetrain.swerve.getChassisSpeeds().omegaRadiansPerSecond)
                        //         .in(RotationsPerSecond) * kAngularVelocityCompensation));
            } else {
                motor.setControl(stopRequest);
            }
        }).withName("turret.moveToCurrentGoal");
    }

    @Override
    public Command moveToPositionCommand(Supplier<POSITION> goalPositionSupplier) {
        return Commands.runOnce(() -> {
            goalPosition = goalPositionSupplier.get().value;
        }).andThen(moveToCurrentGoalCommand()).until(this::atGoal).withName("turret.moveToPosition");
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Angle> goalPositionSupplier) {
        return Commands.runOnce(() -> {
            goalPosition = goalPositionSupplier.get();

        }).andThen(moveToCurrentGoalCommand()).until(this::atGoal).withName("turret.moveToArbitraryPosition");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Angle> delta) {
        return moveToArbitraryPositionCommand(() -> goalPosition.plus(delta.get()))
                .withName("turret.moveToPositionDelta");
    }

    @Override
    public Command holdCurrentPositionCommand() {
        return Commands.run(() -> {
            goalPosition = getPosition();
        }).alongWith(moveToCurrentGoalCommand()).withName("turret.holdCurrentPosition");
    }

    @Override
    public Command resetPositionCommand() {
        return runOnce(() -> resetPosition()).withName("turret.resetPosition");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(
                () -> setVoltage(Volts.of(speed.get() * 12.0)),
                () -> setVoltage(Volts.zero()))
                .withName("turret.setOverridenSpeed");
    }

    @Override
    public Command coastMotorsCommand() {
        return startEnd(() -> {
            motor.stopMotor();
            motor.setNeutralMode(NeutralModeValue.Coast);
        }, () -> {
            motor.setNeutralMode(NeutralModeValue.Brake);

            goalPosition = getPosition();
        }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming).withName("turret.coastMotors");
    }

    /**
     * Determines the shortest path to a given angle by wrapping when shorter.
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
     * Creates a command that has the turret target a given pose on the field.
     * 
     * @param targetPoseSupplier the pose to target
     * @return the command
     */
    public Command trackTargetInPlaceCommand(Supplier<Pose3d> targetPoseSupplier) {
        return Commands.run(() -> {
            Translation2d absoluteTurretPose = getAbsolutePoseInPlace().getTranslation().toTranslation2d();
            Translation2d targetPose = targetPoseSupplier.get().getTranslation().toTranslation2d();

            Rotation2d targetDirection = targetPose.minus(absoluteTurretPose).getAngle();

            // get back to robot-relative rotation
            Rotation2d turretTarget = targetDirection.minus(drivetrain.swerve.getRotation());

            goalPosition = wrapRotation(getPosition(), turretTarget.getMeasure());
        }).alongWith(moveToCurrentGoalCommand()).withName("turret.trackTargetInPlace");
    }

    /**
     * Creates a command that has the turret target a given pose on the field while
     * the robot is moving.
     * 
     * @param targetPoseSupplier the pose to target
     * @return the command
     */
    public Command trackTargetOnTheMoveCommand(Supplier<Pose3d> targetPoseSupplier) {
        return Commands.run(() -> {
            Translation2d absoluteTurretPose = getAbsolutePoseOnTheMove().getTranslation().toTranslation2d();
            Translation2d targetPose = targetPoseSupplier.get().getTranslation().toTranslation2d();

            Rotation2d targetDirection = targetPose.minus(absoluteTurretPose).getAngle();

            // get back to robot-relative rotation
            Rotation2d turretTarget = targetDirection.minus(drivetrain.swerve.getRotation());

            goalPosition = wrapRotation(getPosition(), turretTarget.getMeasure());
        }).alongWith(moveToCurrentGoalCommand()).withName("turret.trackTargetOnTheMove");
    }

    /**
     * A command to run the WPILib System Identification routine quasistatically in
     * the desired direction.
     * 
     * @param direction the desired direction
     * @return the command
     */
    public Command sysIdQuasistaticCommand(SysIdRoutine.Direction direction) {
        return sysIdRoutine.quasistatic(direction).withName("turret.sysIdQuasistatic");
    }

    /**
     * A command to run the WPILib System Identification routine dynamically in the
     * desired direction.
     * 
     * @param direction the desired direction
     * @return the command
     */
    public Command sysIdDynamicCommand(SysIdRoutine.Direction direction) {
        return sysIdRoutine.dynamic(direction).withName("turret.sysIdDynamic");
    }

    /**
     * Get whether the turret is at its target position.
     * 
     * @return true if yes, false otherwise
     */
    @Log
    public boolean atGoal() {
        return getPosition().isNear(goalPosition, TOLERANCE);
    }

    /**
     * Get the pose of the turret.
     * 
     * @return the pose
     */
    @Log(groups = "components")
    public Pose3d getComponentPose() {
        return new Pose3d(Inches.of(-5.25), Inches.of(7.0), Inches.of(13.0),
                new Rotation3d(Radians.zero(), Radians.zero(), getPosition()));
    }

    /**
     * Get the absolute pose of the turret on the field (drivetrain pose + turret
     * pose).
     * 
     * @return the pose of the turret
     */
    @Log
    public Pose3d getAbsolutePoseInPlace() {
        return new Pose3d(drivetrain.swerve.getPose()).plus(new Transform3d(
                getComponentPose().getTranslation(),
                getComponentPose().getRotation()));
    }

    /**
     * Get the absolute pose of the turret on the field (drivetrain pose + turret
     * offset) adjusted for phase delay.
     * 
     * @return the pose of the turret
     */
    @Log
    public Pose3d getAbsolutePoseOnTheMove() {
        return new Pose3d(drivetrain.getPoseAdjustedForPhaseDelay()).plus(new Transform3d(
                getComponentPose().getTranslation(),
                getComponentPose().getRotation()));
    }

    /**
     * Get whether the turret has been zeroed.
     * 
     * @return true if yes, false otherwise
     */
    public boolean getInitialized() {
        return initialized;
    }
}