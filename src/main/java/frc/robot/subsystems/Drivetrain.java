package frc.robot.subsystems;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.techhounds.houndutil.houndlib.subsystems.BaseSwerveDrive;
import com.techhounds.houndutil.houndlib.swerve.KrakenCoaxialSwerveModule.SwerveConstants;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;

public class Drivetrain extends SubsystemBase implements BaseSwerveDrive {
    public static final class Constants {
    }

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
