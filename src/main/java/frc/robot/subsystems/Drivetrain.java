package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.techhounds.houndutil.houndlib.subsystems.BaseSwerveDrive;
import com.techhounds.houndutil.houndlib.swerve.KrakenCoaxialSwerveModule;
import com.techhounds.houndutil.houndlib.swerve.KrakenCoaxialSwerveModule.SwerveConstants;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;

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

        public static final int FRONT_LEFT_DRIVE_MOTOR_ID = 0; // TODO
        public static final int FRONT_LEFT_STEER_MOTOR_ID = 0; // TODO
        public static final Angle FRONT_LEFT_OFFSET = Radians.of(0.0); // TODO

        public static final int FRONT_RIGHT_DRIVE_MOTOR_ID = 0; // TODO
        public static final int FRONT_RIGHT_STEER_MOTOR_ID = 0; // TODO
        public static final Angle FRONT_RIGHT_OFFSET = Radians.of(0.0); // TODO

        public static final int BACK_LEFT_DRIVE_MOTOR_ID = 0; // TODO
        public static final int BACK_LEFT_STEER_MOTOR_ID = 0; // TODO
        public static final Angle BACK_LEFT_OFFSET = Radians.of(0.0); // TODO

        public static final int BACK_RIGHT_DRIVE_MOTOR_ID = 0; // TODO
        public static final int BACK_RIGHT_STEER_MOTOR_ID = 0; // TODO
        public static final Angle BACK_RIGHT_OFFSET = Radians.of(0.0); // TODO
    }

    private final KrakenCoaxialSwerveModule frontLeft = new KrakenCoaxialSwerveModule(0, 0, 0, getName(), false, false,
            false, null, null);

    public Drivetrain() {

    }

    @Override
    public Command teleopDriveCommand(DoubleSupplier xSpeedSupplier, DoubleSupplier ySpeedSupplier,
            DoubleSupplier thetaSpeedSupplier) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'teleopDriveCommand'");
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
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'sysIdDriveQuasistaticCommand'");
    }

    @Override
    public Command sysIdDriveDynamicCommand(Direction direction) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'sysIdDriveDynamicCommand'");
    }

    @Override
    public Command sysIdSteerQuasistaticCommand(Direction direction) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'sysIdSteerQuasistaticCommand'");
    }

    @Override
    public Command sysIdSteerDynamicCommand(Direction direction) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'sysIdSteerDynamicCommand'");
    }

}
