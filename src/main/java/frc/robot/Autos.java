package frc.robot;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.Rotations;

import java.io.IOException;
import java.util.List;

import org.json.simple.parser.ParseException;

import com.pathplanner.lib.path.PathPlannerPath;
import com.techhounds.houndutil.houndauto.AutoRoutine;
import com.techhounds.houndutil.houndlib.DoubleContainer;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.Superstructure;

public class Autos {
    public static AutoRoutine wheelRadiusCharacterization(Drivetrain drivetrain) {
        // wheel radius (meters) = gyro delta (radians) * drive base radius (meters) /
        // wheel position delta (radians)

        DoubleContainer initialGyroRotation = new DoubleContainer(0);
        DoubleContainer initialWheelPosition = new DoubleContainer(0);
        Command command = Commands.sequence(
                drivetrain.teleopDriveCommand(() -> 0, () -> 0, () -> 0.5).alongWith(
                        Commands.waitSeconds(1).andThen(
                                Commands.runOnce(() -> {
                                    initialGyroRotation.value = drivetrain.swerve.getRawYaw().in(Radians);
                                    initialWheelPosition.value = Rotations
                                            .of(drivetrain.swerve.getModulePositions()[0].distanceMeters
                                                    / Drivetrain.Constants.SWERVE_CONSTANTS.WHEEL_CIRCUMFERENCE
                                                            .in(Meters))
                                            .in(Radians);
                                })))
                        .withTimeout(10),

                Commands.waitSeconds(0.5),
                Commands.runOnce(() -> {
                    System.out.println("################################################");
                    System.out.println("######## Wheel Characterization Results ########");
                    System.out.println("################################################");

                    double gyroDelta = drivetrain.swerve.getRawYaw().in(Radians) - initialGyroRotation.value;
                    double wheelPositionDelta = Math.abs(Rotations
                            .of(drivetrain.swerve.getModulePositions()[0].distanceMeters
                                    / Drivetrain.Constants.SWERVE_CONSTANTS.WHEEL_CIRCUMFERENCE.in(Meters))
                            .in(Radians)
                            - initialWheelPosition.value);

                    double wheelRadius = (gyroDelta * Drivetrain.Constants.DRIVE_BASE_RADIUS.in(Meters))
                            / wheelPositionDelta;

                    System.out.println("Gyro Delta (rad): " + gyroDelta);
                    System.out.println("Wheel Position Delta (rad): " + wheelPositionDelta);
                    System.out.println("Wheel Radius (m): " + wheelRadius);
                }));

        return new AutoRoutine("WheelRadius", command, List.of(), Pose2d.kZero);
    }

    public static AutoRoutine Blue_MID_Depot_HPS_Auto_IN(Drivetrain drivetrain) throws IOException, ParseException {
        // this is just a test and should NOT be used for anything. it can be deleted
        // later
        PathPlannerPath path = PathPlannerPath.fromChoreoTrajectory("Blue_MID_Depot_HPS_Auto_IN");

        Command command = drivetrain.followPathCommand(path);

        return new AutoRoutine("Blue_MID_Depot_HPS_Auto_IN", command);
    }

    public static AutoRoutine Move_Out_and_Shoot_Preloads(Drivetrain drivetrain, Superstructure superstructure) {
        Command command = Commands.parallel(
                drivetrain.teleopDriveCommand(() -> 0.0, () -> -0.05, () -> 0.0),
                Commands.sequence(
                        superstructure.prepareShootInPlaceCommand(),
                        superstructure.feedCommand().onlyIf(superstructure.isReadyToShoot)));
        return new AutoRoutine("MOVE_OUT_AND_SHOOT_PRELOAD", command);
    }
}
