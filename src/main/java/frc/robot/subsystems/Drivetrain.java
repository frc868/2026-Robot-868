package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import com.ctre.phoenix6.hardware.Pigeon2;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.techhounds.houndutil.houndlib.subsystems.BaseSwerveDrive;
import com.techhounds.houndutil.houndlib.swerve.KrakenCoaxialSwerveModule;
import com.techhounds.houndutil.houndlib.swerve.KrakenSwerveDrive;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;
import com.techhounds.houndutil.houndlib.swerve.KrakenCoaxialSwerveModule.SwerveConstants;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Velocity;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.subsystems.Drivetrain.Constants.BACK_LEFT;
import frc.robot.subsystems.Drivetrain.Constants.BACK_RIGHT;
import frc.robot.subsystems.Drivetrain.Constants.FRONT_LEFT;
import frc.robot.subsystems.Drivetrain.Constants.FRONT_RIGHT;
import static frc.robot.Constants.Controls.*;

import static frc.robot.subsystems.Drivetrain.Constants.*;

@LoggedObject
public class Drivetrain extends SubsystemBase implements BaseSwerveDrive {
    public static final class Constants {
        public static final SwerveConstants SWERVE_CONSTANTS = new SwerveConstants();
        static {
            SWERVE_CONSTANTS.DRIVE_kP = 0.0;
            SWERVE_CONSTANTS.DRIVE_kI = 0.0;
            SWERVE_CONSTANTS.DRIVE_kD = 0.0;
            SWERVE_CONSTANTS.DRIVE_kS = 0.0;
            SWERVE_CONSTANTS.DRIVE_kV = 0.0;
            SWERVE_CONSTANTS.DRIVE_kA = 0.0;

            SWERVE_CONSTANTS.STEER_kP = 0.0;
            SWERVE_CONSTANTS.STEER_kI = 0.0;
            SWERVE_CONSTANTS.STEER_kD = 0.0;
            SWERVE_CONSTANTS.STEER_kS = 0.0;
            SWERVE_CONSTANTS.STEER_kV = 0.0;
            SWERVE_CONSTANTS.STEER_kA = 0.0;

            SWERVE_CONSTANTS.DRIVE_GEARING = 675.0 / 112.0; // SDS MK5n R2 gearing
            SWERVE_CONSTANTS.STEER_GEARING = 287.0 / 11.0; // SDS MK5n
            SWERVE_CONSTANTS.COUPLING_RATIO = 54.0 / 16.0; // SDS MK5n
            SWERVE_CONSTANTS.DRIVE_ENCODER_ROTATIONS_TO_METERS = SWERVE_CONSTANTS.WHEEL_CIRCUMFERENCE.in(Meters)
                    / SWERVE_CONSTANTS.DRIVE_GEARING;
            SWERVE_CONSTANTS.STEER_ENCODER_ROTATIONS_TO_RADIANS = 2.0 * Math.PI / SWERVE_CONSTANTS.STEER_GEARING;
            SWERVE_CONSTANTS.WHEEL_CIRCUMFERENCE = Inches.of(4.0).times(Math.PI);

            SWERVE_CONSTANTS.MAX_DRIVING_VELOCITY = FeetPerSecond.of(16.8); // TODO test
            SWERVE_CONSTANTS.MAX_DRIVING_ACCELERATION = FeetPerSecondPerSecond.of(0.0); // TODO test
            SWERVE_CONSTANTS.MAX_STEER_VELOCITY = RotationsPerSecond.of(0.0); // TODO test
            SWERVE_CONSTANTS.MAX_STEER_ACCELERATION = RotationsPerSecondPerSecond.of(0.0); // TODO test

            SWERVE_CONSTANTS.DRIVE_CURRENT_LIMIT = Amps.of(85.0);
            SWERVE_CONSTANTS.STEER_CURRENT_LIMIT = Amps.of(30.0);

            SWERVE_CONSTANTS.DRIVE_GEARBOX_REPR = DCMotor.getKrakenX60(1);
            SWERVE_CONSTANTS.STEER_GEARBOX_REPR = DCMotor.getKrakenX44(1);

            SWERVE_CONSTANTS.DRIVE_MOI = KilogramSquareMeters.of(0.01);
            SWERVE_CONSTANTS.STEER_MOI = KilogramSquareMeters.of(0.025);
        }

        public static final double THETA_kP = 0.0; // TODO
        public static final double THETA_kI = 0.0; // TODO
        public static final double THETA_kD = 0.0; // TODO
        public static final AngularVelocity THETA_MAX_VELOCITY = DegreesPerSecond.of(0.0); // TODO
        public static final AngularAcceleration THETA_MAX_ACCELERATION = DegreesPerSecondPerSecond.of(0.0); // TODO

        /** Distance between left and right wheels */
        public static final Distance TRACK_WIDTH = Inches.of(21.75);
        /** Distance between front and back wheels */
        public static final Distance WHEEL_BASE = Inches.of(21.75);

        /** The constants for the swerve module at the front left corner of the bot */
        public static final class FRONT_LEFT {
            public static final int DRIVE_MOTOR_ID = 0; // TODO
            public static final int STEER_MOTOR_ID = 0; // TODO
            public static final int STEER_ENCODER_ID = 0; // TODO
            public static final Angle ENCODER_OFFSET = Radians.of(0.0); // TODO
        }

        /** The constants for the swerve module at the front right corner of the bot */
        public static final class FRONT_RIGHT {
            public static final int DRIVE_MOTOR_ID = 0; // TODO
            public static final int STEER_MOTOR_ID = 0; // TODO
            public static final int STEER_ENCODER_ID = 0; // TODO
            public static final Angle ENCODER_OFFSET = Radians.of(0.0); // TODO
        }

        /** The constants for the swerve module at the back left corner of the bot */
        public static final class BACK_LEFT {
            public static final int DRIVE_MOTOR_ID = 0; // TODO
            public static final int STEER_MOTOR_ID = 0; // TODO
            public static final int STEER_ENCODER_ID = 0; // TODO
            public static final Angle ENCODER_OFFSET = Radians.of(0.0); // TODO
        }

        /** The constants for the swerve module at the back right corner of the bot */
        public static final class BACK_RIGHT {
            public static final int DRIVE_MOTOR_ID = 0; // TODO
            public static final int STEER_MOTOR_ID = 0; // TODO
            public static final int STEER_ENCODER_ID = 0; // TODO
            public static final Angle ENCODER_OFFSET = Radians.of(0.0); // TODO
        }

        public static final int PIGEON_ID = 0; // TODO

        public static final boolean DRIVE_MOTORS_INVERTED = false; // TODO
        public static final boolean STEER_MOTORS_INVERTED = false; // TODO
        public static final boolean STEER_ENCODERS_INVERTED = false; // TODO

        public static final String CAN_BUS = "canivore";

        public static final DriveMode DRIVE_MODE = DriveMode.FIELD_ORIENTED;

        public static final int ODOMETRY_THREAD_PRIORITY = 1;

        public static final Translation2d[] SWERVE_MODULE_LOCATIONS = new Translation2d[] {
                new Translation2d(WHEEL_BASE.in(Meters) / 2, TRACK_WIDTH.in(Meters) / 2),
                new Translation2d(WHEEL_BASE.in(Meters) / 2, -TRACK_WIDTH.in(Meters) / 2),
                new Translation2d(-WHEEL_BASE.in(Meters) / 2, TRACK_WIDTH.in(Meters) / 2),
                new Translation2d(-WHEEL_BASE.in(Meters) / 2, -TRACK_WIDTH.in(Meters) / 2) };

        public static final SwerveDriveKinematics KINEMATICS = new SwerveDriveKinematics(SWERVE_MODULE_LOCATIONS[0],
                SWERVE_MODULE_LOCATIONS[1], SWERVE_MODULE_LOCATIONS[2], SWERVE_MODULE_LOCATIONS[3]);

        public static final SysIdRoutine.Config DRIVE_SYSID_CONFIG = new SysIdRoutine.Config();
        public static final SysIdRoutine.Config STEER_SYSID_CONFIG = new SysIdRoutine.Config();

    }

    /**
     * Whether to override the inputs of the driver for maintaining or turning to a
     * specific angle.
     */
    @Log(groups = "control")
    private boolean isControlledRotationEnabled = false;

    /** The PID controller for moving the robot as a whole */
    @Log(groups = "control")
    private final ProfiledPIDController rotationController = new ProfiledPIDController(
            THETA_kP, THETA_kI, THETA_kD, new TrapezoidProfile.Constraints(0, 0));

    private final KrakenCoaxialSwerveModule frontLeft = new KrakenCoaxialSwerveModule(FRONT_LEFT.DRIVE_MOTOR_ID,
            FRONT_LEFT.STEER_MOTOR_ID, FRONT_LEFT.STEER_ENCODER_ID, CAN_BUS, DRIVE_MOTORS_INVERTED,
            STEER_MOTORS_INVERTED, STEER_ENCODERS_INVERTED, FRONT_LEFT.ENCODER_OFFSET, SWERVE_CONSTANTS);

    private final KrakenCoaxialSwerveModule frontRight = new KrakenCoaxialSwerveModule(FRONT_RIGHT.DRIVE_MOTOR_ID,
            FRONT_RIGHT.STEER_MOTOR_ID, FRONT_RIGHT.STEER_ENCODER_ID, CAN_BUS, DRIVE_MOTORS_INVERTED,
            STEER_MOTORS_INVERTED, STEER_ENCODERS_INVERTED, FRONT_RIGHT.ENCODER_OFFSET, SWERVE_CONSTANTS);

    private final KrakenCoaxialSwerveModule backLeft = new KrakenCoaxialSwerveModule(BACK_LEFT.DRIVE_MOTOR_ID,
            BACK_LEFT.STEER_MOTOR_ID, BACK_LEFT.STEER_ENCODER_ID, CAN_BUS, DRIVE_MOTORS_INVERTED,
            STEER_MOTORS_INVERTED, STEER_ENCODERS_INVERTED, BACK_LEFT.ENCODER_OFFSET, SWERVE_CONSTANTS);

    private final KrakenCoaxialSwerveModule backRight = new KrakenCoaxialSwerveModule(BACK_RIGHT.DRIVE_MOTOR_ID,
            BACK_RIGHT.STEER_MOTOR_ID, BACK_RIGHT.STEER_ENCODER_ID, CAN_BUS, DRIVE_MOTORS_INVERTED,
            STEER_MOTORS_INVERTED, STEER_ENCODERS_INVERTED, BACK_RIGHT.ENCODER_OFFSET, SWERVE_CONSTANTS);

    private final Pigeon2 pigeon = new Pigeon2(PIGEON_ID, CAN_BUS);

    private final KrakenSwerveDrive swerve = new KrakenSwerveDrive(frontLeft, frontRight, backLeft, backRight, pigeon,
            DRIVE_MODE, KINEMATICS, SWERVE_CONSTANTS, this, DRIVE_SYSID_CONFIG, STEER_SYSID_CONFIG,
            ODOMETRY_THREAD_PRIORITY);

    public Drivetrain() {

    }

    @Override
    public Command teleopDriveCommand(DoubleSupplier xSpeedSupplier, DoubleSupplier ySpeedSupplier,
            DoubleSupplier thetaSpeedSupplier) {
        // Initiate speed limiter ojects from SlewRateLimiter
        SlewRateLimiter xSpeedLimiter = new SlewRateLimiter(JOYSTICK_INPUT_RATE_LIMIT);
        SlewRateLimiter ySpeedLimiter = new SlewRateLimiter(JOYSTICK_INPUT_RATE_LIMIT);
        SlewRateLimiter thetaSpeedLimiter = new SlewRateLimiter(JOYSTICK_INPUT_RATE_LIMIT);

        // Add a lambda making local variables related to the values
        return run(() -> {
            double xSpeed = xSpeedSupplier.getAsDouble();
            double ySpeed = ySpeedSupplier.getAsDouble();
            double thetaSpeed = thetaSpeedSupplier.getAsDouble();

            xSpeed = MathUtil.applyDeadband(xSpeed, JOYSTICK_INPUT_DEADBAND);
            ySpeed = MathUtil.applyDeadband(ySpeed, JOYSTICK_INPUT_DEADBAND);
            thetaSpeed = MathUtil.applyDeadband(thetaSpeed, JOYSTICK_INPUT_DEADBAND);

            xSpeed = Math.copySign(Math.pow(xSpeed, JOYSTICK_CURVE_EXP), xSpeed);
            ySpeed = Math.copySign(Math.pow(ySpeed, JOYSTICK_CURVE_EXP), ySpeed);
            thetaSpeed = Math.copySign(Math.pow(thetaSpeed, JOYSTICK_CURVE_EXP), thetaSpeed);

            xSpeed = xSpeedLimiter.calculate(xSpeed);
            ySpeed = ySpeedLimiter.calculate(ySpeed);
            thetaSpeed = thetaSpeedLimiter.calculate(thetaSpeed);

            // Values will show as between -1.0 and 1.0, so multiply by max driving velocity
            // so values will be in m/s
            xSpeed *= SWERVE_CONSTANTS.MAX_DRIVING_VELOCITY.in(MetersPerSecond);
            ySpeed *= SWERVE_CONSTANTS.MAX_DRIVING_VELOCITY.in(MetersPerSecond);
            thetaSpeed *= MAX_ANGULAR_VELOCITY; // In radians per second

            if (isControlledRotationEnabled) {
                thetaSpeed = rotationController.calculate(swerve.getRotation().getRadians());
            }

            swerve.drive(new ChassisSpeeds(xSpeed, ySpeed, thetaSpeed), DriveMode.FIELD_ORIENTED);
        }).withName("drivetrain.teleopDrive");
    }

    @Override
    public Command controlledRotateCommand(DoubleSupplier angle) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'controlledRotateCommand'");
    }

    @Override
    public Command disableControlledRotateCommand() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'disableControlledRotateCommand'");
    }

    @Override
    public Command wheelLockCommand() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'wheelLockCommand'");
    }

    @Override
    public Command turnWheelsToAngleCommand(double angle) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'turnWheelsToAngleCommand'");
    }

    @Override
    public Command driveToPoseCommand(Supplier<Pose2d> pose) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'driveToPoseCommand'");
    }

    @Override
    public Command followPathCommand(PathPlannerPath path) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'followPathCommand'");
    }

    @Override
    public Command driveDeltaCommand(Transform2d delta, PathConstraints constraints) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'driveDeltaCommand'");
    }

    @Override
    public Command setDriveModeCommand(DriveMode driveMode) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'setDriveModeCommand'");
    }

    @Override
    public Command resetGyroCommand() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'resetGyroCommand'");
    }

    @Override
    public Command setDriveCurrentLimitCommand(int currentLimit) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'setDriveCurrentLimitCommand'");
    }

    @Override
    public Command coastMotorsCommand() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'coastMotorsCommand'");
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

}
