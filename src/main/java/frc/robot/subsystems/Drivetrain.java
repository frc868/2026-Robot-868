package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.Drivetrain.Constants.*;

import java.util.Set;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.pathplanner.lib.commands.FollowPathCommand;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.IdealStartingState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.techhounds.houndutil.HoundConstants;
import com.techhounds.houndutil.houndauto.AutoManager;
import com.techhounds.houndutil.houndlib.ChassisAccelerations;
import com.techhounds.houndutil.houndlib.Utils;
import com.techhounds.houndutil.houndlib.subsystems.BaseSwerveDrive;
import com.techhounds.houndutil.houndlib.swerve.KrakenCoaxialSwerveModule;
import com.techhounds.houndutil.houndlib.swerve.KrakenCoaxialSwerveModule.SwerveConstants;
import com.techhounds.houndutil.houndlib.swerve.KrakenSwerveDrive;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;
import com.techhounds.houndutil.houndlog.annotations.SendableLog;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.DeferredCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.Constants.Controls;
import frc.robot.subsystems.Drivetrain.Constants.BACK_LEFT;
import frc.robot.subsystems.Drivetrain.Constants.BACK_RIGHT;
import frc.robot.subsystems.Drivetrain.Constants.FRONT_LEFT;
import frc.robot.subsystems.Drivetrain.Constants.FRONT_RIGHT;

/**
 * The robot's swerve drive subsystem, comprised of four SDS Mk5n swerve
 * modules, each with an X60 to drive and an X44 to steer
 */
@LoggedObject
public class Drivetrain extends SubsystemBase implements BaseSwerveDrive {
    /** The unchanging variables for the robot's drivetrain. */
    public static final class Constants {
        // MODULES
        /** The constants for the swerve module at the front left corner of the bot. */
        public static final class FRONT_LEFT {
            /** The CAN ID of the front right drive motor. */
            public static final int DRIVE_MOTOR_ID = 4;
            /** The CAN ID of the front right steer motor. */
            public static final int STEER_MOTOR_ID = 3;
            /** The CAN ID of the front right steer encoder. */
            public static final int STEER_ENCODER_ID = 0;
            /** The angular offset of the front right steer encoder. */
            public static final Angle ENCODER_OFFSET = Rotations.of(-0.101562 - 0.25);
        }

        /** The constants for the swerve module at the front right corner of the bot. */
        public static final class FRONT_RIGHT {
            /** The CAN ID of the front left drive motor. */
            public static final int DRIVE_MOTOR_ID = 5;
            /** The CAN ID of the front left steer motor. */
            public static final int STEER_MOTOR_ID = 6;
            /** The CAN ID of the front left steer encoder. */
            public static final int STEER_ENCODER_ID = 1;
            /** The angular offset of the front left steer encoder. */
            public static final Angle ENCODER_OFFSET = Rotations.of(-0.164307 - 0.25);
        }

        /** The constants for the swerve module at the back left corner of the bot. */
        public static final class BACK_LEFT {
            /** The CAN ID of the back right drive motor. */
            public static final int DRIVE_MOTOR_ID = 20;
            /** The CAN ID of the back right steer motor. */
            public static final int STEER_MOTOR_ID = 21;
            /** The CAN ID of the back right steer encoder. */
            public static final int STEER_ENCODER_ID = 2;
            /** The angular offset of the back right steer encoder. */
            public static final Angle ENCODER_OFFSET = Rotations.of(0.381592 - 0.25);
        }

        /** The constants for the swerve module at the back right corner of the bot. */
        public static final class BACK_RIGHT {
            /** The CAN ID of the back left drive motor. */
            public static final int DRIVE_MOTOR_ID = 11;
            /** The CAN ID of the back left steer motor. */
            public static final int STEER_MOTOR_ID = 10;
            /** The CAN ID of the back left steer encoder. */
            public static final int STEER_ENCODER_ID = 3;
            /** The angular offset of the back left steer encoder. */
            public static final Angle ENCODER_OFFSET = Rotations.of(0.328613 - 0.25);
        }

        /** The CAN ID of the Pigeon 2.0 gyro. */
        public static final int PIGEON_ID = 0;

        /**
         * The name of the CAN bus containing the drive motors, steer motors, encoders,
         * and pigeon
         */
        public static final String CAN_BUS = "canivore";

        /** Whether to invert all of the drive motors. */
        public static final boolean DRIVE_MOTORS_INVERTED = false;
        /** Whether to invert all of the steer motors. */
        public static final boolean STEER_MOTORS_INVERTED = false;
        /** Whether to invert all of the steer encoders. */
        public static final boolean STEER_ENCODERS_INVERTED = false;

        /** The radius of a swerve module's wheel. */
        public static final Distance WHEEL_RADIUS = Meters.of(0.049418825935407446);

        /** The coefficient of friction of the drive wheel on the playing field. */
        public static final double WHEEL_COF = 1.3;

        /** Constants for all the swerve modules. */
        public static final SwerveConstants SWERVE_CONSTANTS = new SwerveConstants();
        static {
            SWERVE_CONSTANTS.DRIVE_kP = RobotBase.isReal() ? 1.70702 : 0.12;
            SWERVE_CONSTANTS.DRIVE_kI = RobotBase.isReal() ? 0.0 : 0.0;
            SWERVE_CONSTANTS.DRIVE_kD = RobotBase.isReal() ? 0.0 : 0.0;
            SWERVE_CONSTANTS.DRIVE_kS = RobotBase.isReal() ? 0.26907 : 0.0;
            SWERVE_CONSTANTS.DRIVE_kV = RobotBase.isReal() ? 0.62881 : 2.4;
            SWERVE_CONSTANTS.DRIVE_kA = RobotBase.isReal() ? 0.11579 : 0.3;

            SWERVE_CONSTANTS.STEER_kP = RobotBase.isReal() ? 100.0 : 1000.0;
            SWERVE_CONSTANTS.STEER_kI = RobotBase.isReal() ? 0.0 : 0.0;
            SWERVE_CONSTANTS.STEER_kD = RobotBase.isReal() ? 1.0 : 0.4;
            SWERVE_CONSTANTS.STEER_kS = RobotBase.isReal() ? 0.097692 : 0.0;
            SWERVE_CONSTANTS.STEER_kV = RobotBase.isReal() ? 0.09883 : 0.0;
            SWERVE_CONSTANTS.STEER_kA = RobotBase.isReal() ? 0.0024776 : 0.0;

            SWERVE_CONSTANTS.DRIVE_GEARING = 675.0 / 112.0; // SDS MK5n R2 gearing
            SWERVE_CONSTANTS.STEER_GEARING = 287.0 / 11.0; // SDS MK5n
            SWERVE_CONSTANTS.COUPLING_RATIO = 54.0 / 16.0; // SDS MK5n
            SWERVE_CONSTANTS.STEER_ENCODER_ROTATIONS_TO_RADIANS = 2.0 * Math.PI / SWERVE_CONSTANTS.STEER_GEARING;
            SWERVE_CONSTANTS.WHEEL_CIRCUMFERENCE = WHEEL_RADIUS.times(2 * Math.PI);
            SWERVE_CONSTANTS.DRIVE_ENCODER_ROTATIONS_TO_METERS = SWERVE_CONSTANTS.WHEEL_CIRCUMFERENCE.in(Meters)
                    / SWERVE_CONSTANTS.DRIVE_GEARING;

            SWERVE_CONSTANTS.MAX_DRIVING_VELOCITY = FeetPerSecond.of(15.75);
            SWERVE_CONSTANTS.MAX_DRIVING_ACCELERATION = FeetPerSecondPerSecond.of(8.5);
            SWERVE_CONSTANTS.MAX_STEER_VELOCITY = RadiansPerSecond.of(200 * Math.PI);
            SWERVE_CONSTANTS.MAX_STEER_ACCELERATION = RadiansPerSecondPerSecond.of(2000 * Math.PI);

            SWERVE_CONSTANTS.DRIVE_CURRENT_LIMIT = Amps.of(60.0);
            SWERVE_CONSTANTS.STEER_CURRENT_LIMIT = Amps.of(30.0);

            SWERVE_CONSTANTS.DRIVE_GEARBOX_REPR = DCMotor.getKrakenX60(1);
            SWERVE_CONSTANTS.STEER_GEARBOX_REPR = DCMotor.getKrakenX44(1);

            SWERVE_CONSTANTS.DRIVE_MOI = KilogramSquareMeters.of(0.01);
            SWERVE_CONSTANTS.STEER_MOI = KilogramSquareMeters.of(0.025);
        }

        // WHOLE CHASSIS
        /** The priority to start the 250Hz odometry thread. */
        public static final int ODOMETRY_THREAD_PRIORITY = 1;

        /** The P gain for translating the robot as a whole. */
        public static final double XY_kP = 8.0;
        /** The I gain for translating the robot as a whole. */
        public static final double XY_kI = 0.0;
        /** The D gain for translating the robot as a whole. */
        public static final double XY_kD = 0.05;

        /** The P gain for rotating the robot as a whole. */
        public static final double THETA_kP = 8.0;
        /** The I gain for rotating the robot as a whole. */
        public static final double THETA_kI = 0.0;
        /** The D gain for rotating the robot as a whole. */
        public static final double THETA_kD = 0.1;

        /** The maximum velocity of the robot robot as a whole. */
        public static final AngularVelocity THETA_MAX_VELOCITY = RadiansPerSecond.of(10.0);
        /** The maxmimum acceleration of the robot robot as a whole. */
        public static final AngularAcceleration THETA_MAX_ACCELERATION = RadiansPerSecondPerSecond.of(15.0);

        /** The tolerance in the rotational position of the robot as a whole. */
        public static final Distance DRIVE_POSITION_TOLERANCE = Inches.of(RobotBase.isReal() ? 8.0 : 10.0);
        /** The tolerance in the rotational velocity of the robot as a whole. */
        public static final LinearVelocity DRIVE_VELOCITY_TOLERANCE = MetersPerSecond.of(0.05);
        /** The tolerance in the rotational position of the robot as a whole. */
        public static final Angle ROTATION_POSITION_TOLERANCE = Degrees.of(2.5);
        /** The tolerance in the rotational velocity of the robot as a whole. */
        public static final AngularVelocity ROTATION_VELOCITY_TOLERANCE = DegreesPerSecond.of(0.5);

        /** The P gain to use when translating along a trajectory. */
        public static final double PATH_FOLLOWING_TRANSLATION_kP = RobotBase.isReal() ? 3.0 : 3.0;
        /** The P gain to use when rotating along a trajectory. */
        public static final double PATH_FOLLOWING_ROTATION_kP = RobotBase.isReal() ? 3.0 : 2.5;

        /** Used for driving to a specific pose. */
        public static final double XY_FF_MIN_RANGE = 0.1;
        /** Used for driving to a specific pose. */
        public static final double XY_FF_MAX_RANGE = 0.15;

        /** Distance between left and right wheels. */
        public static final Distance TRACK_WIDTH = Inches.of(24.75);
        /** Distance between front and back wheels. */
        public static final Distance WHEEL_BASE = Inches.of(19.25);
        /** The distance between the bot center and swerve modules. */
        public static final Distance DRIVE_BASE_RADIUS = Meters
                .of(Math.hypot(TRACK_WIDTH.div(2.0).in(Meters), WHEEL_BASE.div(2.0).in(Meters)));

        /** The XY offsets of each swerve module wheel from the center of the robot. */
        public static final Translation2d[] SWERVE_MODULE_LOCATIONS = new Translation2d[] {
                new Translation2d(WHEEL_BASE.div(2.0), TRACK_WIDTH.div(2.0)),
                new Translation2d(WHEEL_BASE.div(2.0), TRACK_WIDTH.div(2.0).unaryMinus()),
                new Translation2d(WHEEL_BASE.div(2.0).unaryMinus(), TRACK_WIDTH.div(2.0)),
                new Translation2d(WHEEL_BASE.div(2.0).unaryMinus(), TRACK_WIDTH.div(2.0).unaryMinus()) };
        /** An object representing the locations of each swerve module. */
        public static final SwerveDriveKinematics KINEMATICS = new SwerveDriveKinematics(SWERVE_MODULE_LOCATIONS[0],
                SWERVE_MODULE_LOCATIONS[1], SWERVE_MODULE_LOCATIONS[2], SWERVE_MODULE_LOCATIONS[3]);

        /** The mass of the robot as a whole (bumpers, battery, everything). */
        public static final Mass ROBOT_MASS = Pounds.of(139.0);
        /**
         * The moment of inertia of the robot as a whole (bumpers, battery, everything)
         */
        public static final MomentOfInertia ROBOT_MOI = KilogramSquareMeters.of(6.0);

        /** The time from an output being commanded to it being executed. */
        public static final Time PHASE_DELAY = Seconds.of(0.03);

        /** The SysId routine run by all drive motors. */
        public static final SysIdRoutine.Config DRIVE_SYSID_CONFIG = new SysIdRoutine.Config(Volts.of(1).per(Second),
                Volts.of(7), Seconds.of(10), null);
        /** The SysId routine run by all steer motors. */
        public static final SysIdRoutine.Config STEER_SYSID_CONFIG = new SysIdRoutine.Config(Volts.of(1).per(Second),
                Volts.of(7), Seconds.of(10), null);

        /**
         * The PathPlanner configuration of the robot including information on how it
         * interacts with the field
         */
        public static final RobotConfig ROBOT_CONFIG = new RobotConfig(ROBOT_MASS, ROBOT_MOI,
                new ModuleConfig(WHEEL_RADIUS, SWERVE_CONSTANTS.MAX_DRIVING_VELOCITY, WHEEL_COF,
                        SWERVE_CONSTANTS.DRIVE_GEARBOX_REPR, SWERVE_CONSTANTS.DRIVE_CURRENT_LIMIT, 1),
                SWERVE_MODULE_LOCATIONS);
    }

    /** The drive mode of the robot. */
    public DriveMode driveMode = DriveMode.FIELD_ORIENTED;

    /** Used for driving to a specific pose. */
    @Log(groups = "control")
    private double driveToPoseDistance = 0.0;
    /** Used for driving to a specific pose. */
    @Log(groups = "control")
    private double driveToPoseScalar = 0.0;

    /**
     * Whether to override the inputs of the driver for maintaining or turning to
     * aspecific angle
     */
    @Log(groups = "control")
    private boolean isControlledRotationEnabled = false;

    /** The PID controller for rotating the robot robot as a whole. */
    @Log(groups = "control")
    private final ProfiledPIDController rotationController = new ProfiledPIDController(
            THETA_kP, THETA_kI, THETA_kD, new TrapezoidProfile.Constraints(THETA_MAX_VELOCITY.in(RadiansPerSecond),
                    THETA_MAX_ACCELERATION.in(RadiansPerSecondPerSecond)));

    /** The PID controller for translating the robot robot as a whole. */
    @Log(groups = "control")
    private final ProfiledPIDController driveController = new ProfiledPIDController(XY_kP, XY_kI, XY_kD,
            new TrapezoidProfile.Constraints(SWERVE_CONSTANTS.MAX_DRIVING_VELOCITY.in(MetersPerSecond),
                    SWERVE_CONSTANTS.MAX_DRIVING_ACCELERATION.in(MetersPerSecondPerSecond)));

    /** The front left SDS MK5n swerve module. */
    @Log(groups = "modules")
    private final KrakenCoaxialSwerveModule frontLeft = new KrakenCoaxialSwerveModule(FRONT_LEFT.DRIVE_MOTOR_ID,
            FRONT_LEFT.STEER_MOTOR_ID, FRONT_LEFT.STEER_ENCODER_ID, CAN_BUS, DRIVE_MOTORS_INVERTED,
            STEER_MOTORS_INVERTED, STEER_ENCODERS_INVERTED, FRONT_LEFT.ENCODER_OFFSET, SWERVE_CONSTANTS);

    /** The front right SDS MK5n swerve module. */
    @Log(groups = "modules")
    private final KrakenCoaxialSwerveModule frontRight = new KrakenCoaxialSwerveModule(FRONT_RIGHT.DRIVE_MOTOR_ID,
            FRONT_RIGHT.STEER_MOTOR_ID, FRONT_RIGHT.STEER_ENCODER_ID, CAN_BUS, DRIVE_MOTORS_INVERTED,
            STEER_MOTORS_INVERTED, STEER_ENCODERS_INVERTED, FRONT_RIGHT.ENCODER_OFFSET, SWERVE_CONSTANTS);

    /** The back left SDS MK5n swerve module. */
    @Log(groups = "modules")
    private final KrakenCoaxialSwerveModule backLeft = new KrakenCoaxialSwerveModule(BACK_LEFT.DRIVE_MOTOR_ID,
            BACK_LEFT.STEER_MOTOR_ID, BACK_LEFT.STEER_ENCODER_ID, CAN_BUS, DRIVE_MOTORS_INVERTED,
            STEER_MOTORS_INVERTED, STEER_ENCODERS_INVERTED, BACK_LEFT.ENCODER_OFFSET, SWERVE_CONSTANTS);

    /** The back right SDS MK5n swerve module. */
    @Log(groups = "modules")
    private final KrakenCoaxialSwerveModule backRight = new KrakenCoaxialSwerveModule(BACK_RIGHT.DRIVE_MOTOR_ID,
            BACK_RIGHT.STEER_MOTOR_ID, BACK_RIGHT.STEER_ENCODER_ID, CAN_BUS, DRIVE_MOTORS_INVERTED,
            STEER_MOTORS_INVERTED, STEER_ENCODERS_INVERTED, BACK_RIGHT.ENCODER_OFFSET, SWERVE_CONSTANTS);

    /** The Pigeon 2.0 gyro. */
    @Log
    @SendableLog(name = "pigeonSendable")
    private final Pigeon2 pigeon = new Pigeon2(PIGEON_ID, CAN_BUS);

    /**
     * The swerve drive object composed of four coaxial swerve modules. New for 2026
     */
    @Log
    public final KrakenSwerveDrive swerve = new KrakenSwerveDrive(frontLeft, frontRight, backLeft, backRight, pigeon,
            driveMode, KINEMATICS, SWERVE_CONSTANTS, this, DRIVE_SYSID_CONFIG, STEER_SYSID_CONFIG,
            ODOMETRY_THREAD_PRIORITY);

    /** The positions of the modules in the previous loop. */
    private SwerveModulePosition[] lastModulePositions = swerve.getModulePositions();

    private ChassisSpeeds lastFieldRelativeChassisSpeeds = swerve.getChassisSpeeds();

    /** Whether the subsystem has been zeroed. Always true in sim. */
    private boolean initialized = RobotBase.isSimulation();

    /** Initialize the drivetrain. */
    public Drivetrain() {
        rotationController.setTolerance(ROTATION_POSITION_TOLERANCE.in(Radians),
                ROTATION_VELOCITY_TOLERANCE.in(RadiansPerSecond));
        rotationController.enableContinuousInput(0.0, 2.0 * Math.PI);

        driveController.setTolerance(DRIVE_POSITION_TOLERANCE.in(Meters), DRIVE_VELOCITY_TOLERANCE.in(MetersPerSecond));

        // pigeon upside down (numbers from calibration in Tuner X)
        Pigeon2Configuration pigeonConfig = new Pigeon2Configuration();
        pigeonConfig.MountPose.withMountPoseRoll(179.715);
        pigeonConfig.MountPose.withMountPoseYaw(95.074);
        pigeonConfig.MountPose.withMountPosePitch(0.285);
        pigeon.getConfigurator().apply(pigeonConfig);
    }

    /** Draw the robot on a Field2d every 20ms. */
    @Override
    public void periodic() {
        swerve.drawRobotOnField(AutoManager.getInstance().getField());

        lastFieldRelativeChassisSpeeds = swerve.getFieldRelativeSpeeds();
    }

    /** Update simulation specific variables every 20ms. */
    @Override
    public void simulationPeriodic() {
        SwerveModulePosition[] currentPositions = swerve.getModulePositions();
        SwerveModulePosition[] deltas = new SwerveModulePosition[4];

        for (int i = 0; i < 4; i++) {
            deltas[i] = new SwerveModulePosition(
                    currentPositions[i].distanceMeters - lastModulePositions[i].distanceMeters,
                    currentPositions[i].angle);
        }

        pigeon.getSimState().setRawYaw(pigeon.getYaw().getValueAsDouble() +
                Units.radiansToDegrees(KINEMATICS.toTwist2d(deltas).dtheta));

        lastModulePositions = currentPositions;
    }

    @Override
    public void resetGyro() {
        pigeon.setYaw(Degrees.of(0.0));

        initialized = true;
    }

    @Override
    public Command teleopDriveCommand(DoubleSupplier xSpeedSupplier, DoubleSupplier ySpeedSupplier,
            DoubleSupplier thetaSpeedSupplier) {

        // Initiate speed limiter ojects from SlewRateLimiter
        SlewRateLimiter xSpeedLimiter = new SlewRateLimiter(Controls.JOYSTICK_INPUT_RATE_LIMIT);
        SlewRateLimiter ySpeedLimiter = new SlewRateLimiter(Controls.JOYSTICK_INPUT_RATE_LIMIT);
        SlewRateLimiter thetaSpeedLimiter = new SlewRateLimiter(Controls.JOYSTICK_INPUT_RATE_LIMIT);

        // Add a lambda making local variables related to the values
        return run(() -> {
            double xSpeed = xSpeedSupplier.getAsDouble();
            double ySpeed = ySpeedSupplier.getAsDouble();
            double thetaSpeed = thetaSpeedSupplier.getAsDouble();

            xSpeed = MathUtil.applyDeadband(xSpeed, Controls.JOYSTICK_INPUT_DEADBAND);
            ySpeed = MathUtil.applyDeadband(ySpeed, Controls.JOYSTICK_INPUT_DEADBAND);
            thetaSpeed = MathUtil.applyDeadband(thetaSpeed, Controls.JOYSTICK_INPUT_DEADBAND);

            xSpeed = Math.copySign(Math.pow(xSpeed, Controls.JOYSTICK_CURVE_EXP), xSpeed);
            ySpeed = Math.copySign(Math.pow(ySpeed, Controls.JOYSTICK_CURVE_EXP), ySpeed);
            thetaSpeed = Math.copySign(Math.pow(thetaSpeed, Controls.JOYSTICK_ROT_CURVE_EXP), thetaSpeed);

            xSpeed = xSpeedLimiter.calculate(xSpeed);
            ySpeed = ySpeedLimiter.calculate(ySpeed);
            thetaSpeed = thetaSpeedLimiter.calculate(thetaSpeed);

            // Values will show as between -1.0 and 1.0, so multiply by max driving velocity
            // so values will be in m/s
            xSpeed *= SWERVE_CONSTANTS.MAX_DRIVING_VELOCITY.in(MetersPerSecond);
            ySpeed *= SWERVE_CONSTANTS.MAX_DRIVING_VELOCITY.in(MetersPerSecond);
            thetaSpeed *= THETA_MAX_VELOCITY.in(RadiansPerSecond);

            if (isControlledRotationEnabled) {
                if (rotationController.atGoal()) {
                    isControlledRotationEnabled = false;
                } else {
                    thetaSpeed = rotationController.calculate(swerve.getRotation().getRadians());
                }
            }

            if (!initialized) {
                xSpeed *= .5;
                ySpeed *= .5;
                thetaSpeed *= .75;
            }

            swerve.drive(new ChassisSpeeds(xSpeed, ySpeed, thetaSpeed), driveMode);
        }).withName("drivetrain.teleopDrive");
    }

    @Override
    public Command controlledRotateCommand(Supplier<Angle> angle) {
        return Commands.runOnce(() -> {
            if (!isControlledRotationEnabled) {
                rotationController.reset(swerve.getRotation().getRadians());
            }
            isControlledRotationEnabled = true;
            if (Utils.isRobotRedAlliance())
                rotationController.setGoal(angle.get().in(Radians) + Math.PI);
            else
                rotationController.setGoal(angle.get().in(Radians));
        }).withName("drivetrain.controlledRotateCommand");
    }

    @Override
    public Command disableControlledRotateCommand() {
        return Commands.runOnce(() -> {
            isControlledRotationEnabled = false;
        }).withName("drivetrain.disableControlledRotateCommand");
    }

    @Override
    public Command wheelLockCommand() {
        return run(() -> {
            swerve.setStates(new SwerveModuleState[] {
                    new SwerveModuleState(0, Rotation2d.fromDegrees(45)),
                    new SwerveModuleState(0, Rotation2d.fromDegrees(-45)),
                    new SwerveModuleState(0, Rotation2d.fromDegrees(-45)),
                    new SwerveModuleState(0, Rotation2d.fromDegrees(45))
            });
        }).withName("drivetrain.wheelLock");
    }

    @Override
    public Command turnWheelsToAngleCommand(Angle angle) {
        return runOnce(() -> {
            swerve.setStates(new SwerveModuleState[] {
                    new SwerveModuleState(0, new Rotation2d(angle)),
                    new SwerveModuleState(0, new Rotation2d(angle)),
                    new SwerveModuleState(0, new Rotation2d(angle)),
                    new SwerveModuleState(0, new Rotation2d(angle))
            });
        }).withName("drivetrain.turnWheelsToAngle");
    }

    @Override
    public Command driveToPoseCommand(Supplier<Pose2d> poseSupplier) {
        return Commands.runOnce(() -> {
            Translation2d currentPosition = swerve.getPrecisePose().getTranslation();
            Translation2d targetPosition = poseSupplier.get().getTranslation();

            Translation2d toTarget = targetPosition.minus(currentPosition);
            Rotation2d directionToTarget = toTarget.getAngle();

            ChassisSpeeds currentSpeeds = swerve.getFieldRelativeSpeeds();
            Translation2d currentVelocity = new Translation2d(currentSpeeds.vxMetersPerSecond,
                    currentSpeeds.vyMetersPerSecond);

            double velocityTarget = -currentVelocity.getNorm() * Math.cos(
                    currentVelocity.getAngle().minus(directionToTarget).getRadians());

            driveController.reset(toTarget.getNorm(), velocityTarget < 0 ? velocityTarget : 0);
            rotationController.reset(swerve.getPrecisePose().getRotation().getRadians());
        }).andThen(run(() -> {
            driveController.reset(
                    swerve.getPrecisePose().getTranslation().getDistance(poseSupplier.get().getTranslation()),
                    driveController.getSetpoint().velocity);
            // using one controller (distance from pose) compared to two (x and y distance)
            // so that we move in a straight line and not a curve
            driveToPoseDistance = swerve.getPrecisePose().getTranslation()
                    .getDistance(poseSupplier.get().getTranslation());

            // prevents fast swapping of feedforward back and forth around setpoint
            double ffScaler = MathUtil.clamp(
                    (driveToPoseDistance - XY_FF_MIN_RANGE) / (XY_FF_MAX_RANGE - XY_FF_MIN_RANGE),
                    0.0,
                    1.0);

            driveToPoseScalar = driveController.getSetpoint().velocity * ffScaler + driveController.calculate(
                    driveToPoseDistance, 0.0);
            if (Utils.isRobotRedAlliance()) {
                driveToPoseScalar *= -1;
            }
            if (driveController.atGoal())
                driveToPoseScalar = 0.0;

            double thetaVelocity = rotationController.getSetpoint().velocity * ffScaler
                    + rotationController.calculate(swerve.getPrecisePose().getRotation().getRadians(),
                            poseSupplier.get().getRotation().getRadians());

            Translation2d driveVelocity = new Pose2d(
                    new Translation2d(),
                    swerve.getPrecisePose().getTranslation().minus(poseSupplier.get().getTranslation()).getAngle())
                    .transformBy(new Transform2d(driveToPoseScalar, 0, Rotation2d.kZero))
                    .getTranslation();

            swerve.driveClosedLoop(
                    new ChassisSpeeds(
                            driveVelocity.getX(),
                            driveVelocity.getY(),
                            thetaVelocity),
                    DriveMode.FIELD_ORIENTED);
        })).finallyDo(swerve::stop).withName("drivetrain.driveToPose");
    }

    /**
     * Creates a command that drives the robot chassis to a specific pose. Will
     * self-cancel upon reaching the desired pose.
     * 
     * @param poseSupplier a supplier of the desired pose
     * @return the command
     */
    public Command driveToPoseUntilAtGoalCommand(Supplier<Pose2d> poseSupplier) {
        return driveToPoseCommand(poseSupplier)
                .until(() -> Meters.of(poseSupplier.get().minus(swerve.getPrecisePose()).getTranslation().getNorm())
                        .isNear(Meters.zero(), DRIVE_POSITION_TOLERANCE))
                .finallyDo(swerve::stop).withName("drivetrain.driveToPoseUntilAtGoal");
    }

    @Override
    public Command followPathCommand(PathPlannerPath path) {
        return new FollowPathCommand(path, swerve::getPrecisePose, swerve::getChassisSpeeds, swerve::driveClosedLoop,
                new PPHolonomicDriveController(new PIDConstants(PATH_FOLLOWING_TRANSLATION_kP),
                        new PIDConstants(PATH_FOLLOWING_ROTATION_kP)),
                ROBOT_CONFIG, () -> Utils.isRobotRedAlliance(), this)
                .finallyDo(swerve::stop).withName("drivetrain.followPathCommand");
    }

    @Override
    public Command driveDeltaCommand(Transform2d delta, PathConstraints constraints) {
        return new DeferredCommand(() -> followPathCommand(
                new PathPlannerPath(PathPlannerPath.waypointsFromPoses(swerve.getPose(), swerve.getPose().plus(delta)),
                        constraints, new IdealStartingState(0.0, swerve.getRotation()),
                        new GoalEndState(0.0, swerve.getRotation().plus(delta.getRotation())))),
                Set.of(this)).finallyDo(swerve::stop).withName("drivetrain.driveDelta");
    }

    @Override
    public Command setDriveModeCommand(DriveMode driveMode) {
        return Commands.runOnce(() -> {
            this.driveMode = driveMode;
        }).withName("drivetrain.setDriveMode");
    }

    @Override
    public Command resetGyroCommand() {
        return runOnce(() -> {
            resetGyro();
        });
    }

    @Override
    public Command setDriveCurrentLimitCommand(Current currentLimit) {
        return Commands.runOnce(() -> {
            swerve.setDriveCurrentLimits((int) currentLimit.in(Amps));
        }).withName("drivetrain.setDriveCurrentLimit");
    }

    @Override
    public Command coastMotorsCommand() {
        return startEnd(() -> {
            swerve.stop();
            swerve.setMotorNeutralModes(NeutralModeValue.Coast);
        }, () -> {
            swerve.setMotorNeutralModes(NeutralModeValue.Brake);
        }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming).withName("drivetrain.coastMotors");
    }

    @Override
    public Command sysIdDriveQuasistaticCommand(Direction direction) {
        return swerve.getSysIdDrive().quasistatic(direction).withName("drivetrain.sysIdDriveQuasistatic");
    }

    @Override
    public Command sysIdDriveDynamicCommand(Direction direction) {
        return swerve.getSysIdDrive().dynamic(direction).withName("drivetrain.sysIdDriveDynamic");
    }

    @Override
    public Command sysIdSteerQuasistaticCommand(Direction direction) {
        return swerve.getSysIdSteer().quasistatic(direction).withName("drivetrain.sysIdSteerQuasistatic");
    }

    @Override
    public Command sysIdSteerDynamicCommand(Direction direction) {
        return swerve.getSysIdSteer().dynamic(direction).withName("drivetrain.sysIdSteerDynamic");
    }

    /**
     * Get the current field-relative accelerations of the robot.
     * 
     * @return the accelerations
     */
    public ChassisAccelerations getFieldRelativeAccelerations() {
        return new ChassisAccelerations(swerve.getFieldRelativeSpeeds(), lastFieldRelativeChassisSpeeds,
                HoundConstants.LOOP_TIME.in(Seconds));
    }

    /**
     * Creates a command that has the robot stay on a line described by a pose on
     * the line and the direction it faces.
     * 
     * @param poseSupplier              a supplier of the pose on the line
     * @param rotationTransformSupplier a supplier of the way the robot should face
     *                                  while on the line
     * @param xJoystickSupplier         a supplier of joystick x-axis input
     * @param yJoystickSupplier         a supplier of joystick y-axis input
     * @return
     */
    public Command lockToLineCommand(Supplier<Pose2d> poseSupplier, Supplier<Rotation2d> rotationTransformSupplier,
            DoubleSupplier xJoystickSupplier, DoubleSupplier yJoystickSupplier) {
        SlewRateLimiter xSpeedLimiter = new SlewRateLimiter(Controls.JOYSTICK_INPUT_RATE_LIMIT);
        SlewRateLimiter ySpeedLimiter = new SlewRateLimiter(Controls.JOYSTICK_INPUT_RATE_LIMIT);

        return Commands.runOnce(() -> {
            Translation2d currentPos = swerve.getPrecisePose().getTranslation();
            Pose2d closestPoseOnLine = Utils.getClosestPoseOnLine(swerve.getPrecisePose(), poseSupplier.get());
            Translation2d closestPos = closestPoseOnLine.getTranslation();

            Rotation2d lineDirection = poseSupplier.get().getRotation();

            Translation2d toLine = closestPos.minus(currentPos);

            Translation2d perpToLine = new Translation2d(-lineDirection.getSin(), lineDirection.getCos());

            double signedPerpendicularDistance = toLine.getX() * perpToLine.getX() + toLine.getY() * perpToLine.getY();

            Translation2d fieldRelativeVelocity = new Translation2d(
                    swerve.getFieldRelativeSpeeds().vxMetersPerSecond,
                    swerve.getFieldRelativeSpeeds().vyMetersPerSecond);

            double signedPerpendicularVelocity = fieldRelativeVelocity.getX() * perpToLine.getX() +
                    fieldRelativeVelocity.getY() * perpToLine.getY();

            driveController.reset(-signedPerpendicularDistance,
                    signedPerpendicularDistance < 0 ? signedPerpendicularVelocity : 0);
            rotationController.reset(swerve.getPrecisePose().getRotation().getRadians());
        }).andThen(run(() -> {
            Pose2d pose = poseSupplier.get();
            double cosTheta = pose.getRotation().getCos();
            double sinTheta = pose.getRotation().getSin();

            // formula for distance between point and line given Ax + By + C = 0
            driveToPoseDistance = Utils.getLineDistance(swerve.getPrecisePose(), pose);

            double ySpeedRelStage = driveController.calculate(driveToPoseDistance, 0.0)
                    + driveController.getSetpoint().velocity;

            double xJoystick = xJoystickSupplier.getAsDouble();
            xJoystick = MathUtil.applyDeadband(xJoystick, Controls.JOYSTICK_INPUT_DEADBAND);
            xJoystick = Math.copySign(Math.pow(xJoystick, Controls.JOYSTICK_CURVE_EXP), xJoystick);
            xJoystick = xSpeedLimiter.calculate(xJoystick);
            xJoystick *= SWERVE_CONSTANTS.MAX_DRIVING_VELOCITY.in(MetersPerSecond);
            if (Utils.isRobotRedAlliance()) {
                xJoystick *= -1;
            }

            double yJoystick = yJoystickSupplier.getAsDouble();
            yJoystick = MathUtil.applyDeadband(yJoystick, Controls.JOYSTICK_INPUT_DEADBAND);
            yJoystick = Math.copySign(Math.pow(yJoystick, Controls.JOYSTICK_CURVE_EXP), yJoystick);
            yJoystick = ySpeedLimiter.calculate(yJoystick);
            yJoystick *= SWERVE_CONSTANTS.MAX_DRIVING_VELOCITY.in(MetersPerSecond);
            if (Utils.isRobotRedAlliance()) {
                yJoystick *= -1;
            }

            // transforms the vector created by the joystick input to the line created by
            // extending the ray from the trap to the edge of the field
            double lineDirX = Math.cos(pose.getRotation().getRadians());
            double lineDirY = Math.sin(pose.getRotation().getRadians());

            double xJoystickSpeedRelStage = xJoystick * lineDirX + yJoystick * lineDirY;

            double xSpeed = xJoystickSpeedRelStage * cosTheta - ySpeedRelStage * sinTheta;
            double ySpeed = xJoystickSpeedRelStage * sinTheta + ySpeedRelStage * cosTheta;

            if (Utils.isRobotRedAlliance()) {
                xSpeed *= -1;
                ySpeed *= -1;
            }

            double thetaSpeed = rotationController.calculate(swerve.getRotation().getRadians(),
                    pose.getRotation().plus(rotationTransformSupplier.get()).getRadians());

            swerve.driveClosedLoop(new ChassisSpeeds(xSpeed, ySpeed, thetaSpeed), DriveMode.FIELD_ORIENTED);
        })).withName("drivetrain.lockToLine");
    }

    /**
     * Gets the pose of the drivetrain adjusted for the robot's phase delay.
     * Idea credit to 6328 Mechanical Advantage.
     * 
     * @return the adjusted pose
     */
    @Log
    public Pose2d getPoseAdjustedForPhaseDelay() {
        return swerve.getPose().exp(new Twist2d(
                swerve.getChassisSpeeds().vxMetersPerSecond * PHASE_DELAY.in(Seconds),
                swerve.getChassisSpeeds().vyMetersPerSecond * PHASE_DELAY.in(Seconds),
                swerve.getChassisSpeeds().omegaRadiansPerSecond * PHASE_DELAY.in(Seconds)));
    }

    /**
     * Creates a command that has the robot rotate to the closest 45 degree angle.
     * 
     * @return the command
     */
    public Command snapToNearestDiagonalCommand() {
        return controlledRotateCommand(() -> {
            double current = MathUtil.inputModulus(
                    swerve.getRawYaw().in(Degrees),
                    -180.0,
                    180.0);

            double snapped = Math.round((current - 45.0) / 90.0) * 90.0 + 45.0;

            snapped = MathUtil.inputModulus(snapped, -180.0, 180.0);

            return Degrees.of(snapped);
        }).withName("drivetrain.snapToNearestDiagonal");
    }

    /**
     * Get whether the drivetrain has been zeroed.
     * 
     * @return true if yes, false otherwise
     */
    public boolean getInitialized() {
        return initialized;
    }
}