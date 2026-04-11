package frc.robot;

import static edu.wpi.first.units.Units.*;

import java.io.IOException;
import java.util.List;
import java.util.function.Supplier;

import org.json.simple.parser.ParseException;

import com.pathplanner.lib.path.PathPlannerPath;
import com.techhounds.houndutil.houndauto.AutoRoutine;
import com.techhounds.houndutil.houndauto.Reflector;
import com.techhounds.houndutil.houndlib.DoubleContainer;
import com.techhounds.houndutil.houndlib.Utils;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.FieldConstants;
import frc.robot.subsystems.*;

public class Autos {
    public static Pose2d rotateBluePoseIfNecessary(Pose2d original) {
        return Utils.shouldFlipValueToRed()
                ? Reflector.rotatePoseAcrossField(original, FieldConstants.FIELD_LENGTH.in(Meters),
                        FieldConstants.FIELD_WIDTH.in(Meters))
                : original;
    }

    // first pass needs to hit far side but bumpers can't fully cross
    // second pass should be close side
    public static AutoRoutine Neutral_Passing_Right(Drivetrain drivetrain, Superstructure superstructure, Intake intake,
            ShotCalculator shotCalculator) throws IOException, ParseException {
        PathPlannerPath toIntake = PathPlannerPath.fromChoreoTrajectory("Neutral_Passing", 0);
        PathPlannerPath intaking1 = PathPlannerPath.fromChoreoTrajectory("Neutral_Passing", 1);
        PathPlannerPath underTrench = PathPlannerPath.fromChoreoTrajectory("Neutral_Passing", 2);
        PathPlannerPath intaking2 = PathPlannerPath.fromChoreoTrajectory("Neutral_Passing", 3);

        Pose2d startingPose = toIntake.getStartingHolonomicPose().get();

        // the pose to pass to so we don't briefly switch to the left passing pose when
        // over the midline by using adaptive
        Supplier<Pose3d> passingPoseSupplier = () -> Utils.shouldFlipValueToRed()
                ? Constants.FieldConstants.RIGHT_RED_PASSING_POSE
                : Constants.FieldConstants.RIGHT_BLUE_PASSING_POSE;

        Command command = Commands.sequence(
                Commands.waitSeconds(0.2),
                Commands.deadline(
                        drivetrain.followPathCommand(toIntake),
                        Commands.waitSeconds(1.0)
                                .andThen(intake.moveToPositionCommand(
                                        () -> Intake.Constants.LINEAR.POSITION.EXTENDED).asProxy())),
                Commands.deadline(
                        drivetrain.followPathCommand(intaking1),
                        superstructure.prepareShootToArbitraryPoseCommand(
                                () -> shotCalculator.getEffectiveTargetPose(passingPoseSupplier.get(), true)),
                        Commands.waitSeconds(0.5).andThen(superstructure.feedCommand())),
                drivetrain.driveToPoseCommand(
                        () -> rotateBluePoseIfNecessary(underTrench.getStartingHolonomicPose().get()))
                        .until(drivetrain.isAtGoal).withTimeout(2.0),
                drivetrain.followPathCommand(underTrench),
                Commands.parallel(
                        drivetrain.followPathCommand(intaking2),
                        superstructure.prepareHubScoreOnTheMoveCommand(),
                        Commands.waitSeconds(0.5)
                                .andThen(superstructure.feedCommand().alongWith(Commands.waitSeconds(6.0)
                                        .andThen(intake.moveToPositionCommand(
                                                () -> Intake.Constants.LINEAR.POSITION.STOW).asProxy())))));

        return new AutoRoutine("Neutral_Passing_Right", command, List.of(toIntake, intaking1, underTrench, intaking2),
                startingPose);
    }

    /**
     * Creates an autonomous routine that begins in the left trench, moves to intake
     * from center, comes back over the bump, scores while moving back to trench,
     * and then repeats. Ends by moving to neutral to prepare for transition
     * 
     * @param drivetrain
     * @param superstructure
     * @param intake
     * @return the routine
     * @throws IOException    if the file cannot be read
     * @throws ParseException If the JSON cannot be parsed
     */
    public static AutoRoutine Two_Swipe_Left(Drivetrain drivetrain, Superstructure superstructure, Intake intake)
            throws IOException, ParseException {
        PathPlannerPath toIntakeAndScore1 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe", 0);
        PathPlannerPath toTrench1 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe", 1);
        PathPlannerPath toIntakeAndScore2 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe", 2);
        PathPlannerPath toTrench2 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe", 3);
        PathPlannerPath toNeutral = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe", 4);

        Pose2d startingPose = toIntakeAndScore1.getStartingHolonomicPose().get();

        Command command = Commands.sequence(
                Commands.deadline(
                        drivetrain.followPathCommand(toIntakeAndScore1),
                        intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.EXTENDED).asProxy()),
                Commands.deadline(
                        drivetrain.followPathCommand(toTrench1),
                        superstructure.prepareHubScoreOnTheMoveCommand(),
                        Commands.sequence(
                                Commands.waitUntil(superstructure.isReadyToShoot),
                                superstructure.feedCommand())),
                drivetrain.driveToPoseCommand(
                        () -> rotateBluePoseIfNecessary(toIntakeAndScore2.getStartingHolonomicPose().get()))
                        .until(drivetrain.isAtGoal).withTimeout(2.0),
                Commands.deadline(
                        drivetrain.followPathCommand(toIntakeAndScore2),
                        intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.EXTENDED).asProxy()),
                Commands.deadline(
                        drivetrain.followPathCommand(toTrench2),
                        superstructure.prepareHubScoreOnTheMoveCommand(),
                        Commands.sequence(
                                Commands.waitUntil(superstructure.isReadyToShoot),
                                superstructure.feedCommand())),
                drivetrain.driveToPoseCommand(
                        () -> rotateBluePoseIfNecessary(toNeutral.getStartingHolonomicPose().get()))
                        .until(drivetrain.isAtGoal).withTimeout(2.0),
                drivetrain.followPathCommand(toNeutral));

        return new AutoRoutine("Two_Swipe_Left", command,
                List.of(toIntakeAndScore1, toTrench1, toIntakeAndScore2, toTrench2), startingPose);
    }

    /**
     * Creates an autonomous routine that begins in the right trench, moves to
     * intake
     * from center, comes back over the bump, scores while moving back to trench,
     * and then repeats. Ends by moving to neutral to prepare for transition
     * 
     * @param drivetrain
     * @param superstructure
     * @param intake
     * @return the routine
     * @throws IOException    if the file cannot be read
     * @throws ParseException If the JSON cannot be parsed
     */
    public static AutoRoutine Two_Swipe_Right(Drivetrain drivetrain, Superstructure superstructure, Intake intake)
            throws IOException, ParseException {
        PathPlannerPath toIntakeAndScore1 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe", 0).mirrorPath();
        PathPlannerPath toTrench1 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe", 1).mirrorPath();
        PathPlannerPath toIntakeAndScore2 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe", 2).mirrorPath();
        PathPlannerPath toTrench2 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe", 3).mirrorPath();
        PathPlannerPath toNeutral = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe", 4).mirrorPath();

        Pose2d startingPose = toIntakeAndScore1.getStartingHolonomicPose().get();

        Command command = Commands.sequence(
                Commands.deadline(
                        drivetrain.followPathCommand(toIntakeAndScore1),
                        intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.EXTENDED).asProxy()),
                Commands.deadline(
                        drivetrain.followPathCommand(toTrench1),
                        superstructure.prepareHubScoreOnTheMoveCommand(),
                        Commands.sequence(
                                Commands.waitUntil(superstructure.isReadyToShoot),
                                superstructure.feedCommand())),
                drivetrain.driveToPoseCommand(
                        () -> rotateBluePoseIfNecessary(toIntakeAndScore2.getStartingHolonomicPose().get()))
                        .until(drivetrain.isAtGoal).withTimeout(2.0),
                Commands.deadline(
                        drivetrain.followPathCommand(toIntakeAndScore2),
                        intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.EXTENDED).asProxy()),
                Commands.deadline(
                        drivetrain.followPathCommand(toTrench2),
                        superstructure.prepareHubScoreOnTheMoveCommand(),
                        Commands.sequence(
                                Commands.waitUntil(superstructure.isReadyToShoot),
                                superstructure.feedCommand())),
                drivetrain.driveToPoseCommand(
                        () -> rotateBluePoseIfNecessary(toNeutral.getStartingHolonomicPose().get()))
                        .until(drivetrain.isAtGoal).withTimeout(2.0),
                drivetrain.followPathCommand(toNeutral));

        return new AutoRoutine("Two_Swipe_Right", command,
                List.of(toIntakeAndScore1, toTrench1, toIntakeAndScore2, toTrench2), startingPose);
    }

    public static AutoRoutine One_Swipe_Right(Drivetrain drivetrain, Superstructure superstructure, Intake intake)
            throws IOException, ParseException {
        PathPlannerPath toIntakeAndScore1 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe", 0).mirrorPath();

        Pose2d startingPose = toIntakeAndScore1.getStartingHolonomicPose().get();

        Command command = Commands.sequence(
                Commands.waitSeconds(0.2),
                Commands.parallel(
                        drivetrain.followPathCommand(toIntakeAndScore1),
                        intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.EXTENDED).asProxy()),
                Commands.waitSeconds(0.2),
                Commands.parallel(
                        superstructure.prepareHubScoreInPlaceCommand(),
                        Commands.sequence(
                                Commands.waitSeconds(1.0),
                                superstructure.feedCommand()),
                        Commands.waitSeconds(6.0)
                                .andThen(intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.STOW)
                                        .asProxy())));

        return new AutoRoutine("One_Swipe_Right", command, List.of(toIntakeAndScore1), startingPose);
    }

    public static AutoRoutine One_Swipe_Left(Drivetrain drivetrain, Superstructure superstructure, Intake intake)
            throws IOException, ParseException {
        PathPlannerPath toIntakeAndScore1 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe", 0);

        Pose2d startingPose = toIntakeAndScore1.getStartingHolonomicPose().get();

        Command command = Commands.sequence(
                Commands.waitSeconds(0.2),
                Commands.parallel(
                        drivetrain.followPathCommand(toIntakeAndScore1),
                        intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.EXTENDED).asProxy()),
                Commands.waitSeconds(0.2),
                Commands.parallel(
                        superstructure.prepareHubScoreInPlaceCommand(),
                        Commands.sequence(
                                Commands.waitSeconds(1.0),
                                superstructure.feedCommand()),
                        Commands.waitSeconds(6.0)
                                .andThen(intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.STOW)
                                        .asProxy())));

        return new AutoRoutine("One_Swipe_Left", command, List.of(toIntakeAndScore1), startingPose);
    }

    public static AutoRoutine LeftSide(Drivetrain drivetrain, Superstructure superstructure, Intake intake)
            throws IOException, ParseException {
        PathPlannerPath split1 = PathPlannerPath.fromChoreoTrajectory("LeftSideAuto", 0);
        PathPlannerPath split2 = PathPlannerPath.fromChoreoTrajectory("LeftSideAuto", 1);
        PathPlannerPath split3 = PathPlannerPath.fromChoreoTrajectory("LeftScorePosition", 0);

        Pose2d startingPose = split1.getStartingHolonomicPose()
                .orElseThrow(() -> new IllegalStateException("Segment 0 has no starting holonomic pose"));

        Command command = Commands.sequence(
                intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.EXTENDED).withTimeout(0.5),

                Commands.deadline(
                        drivetrain.followPathCommand(split1),
                        intake.runRollersCommand()),
                drivetrain.followPathCommand(split2),
                drivetrain.followPathCommand(split3),

                Commands.waitSeconds(1.),
                Commands.sequence(
                        Commands.waitUntil(superstructure.isReadyToShoot),
                        superstructure.feedCommand())
                        .alongWith(intake.shuffleCommand())
                        .withTimeout(10));

        return new AutoRoutine("LeftSide", command, List.of(split1), startingPose);
    }

    public static AutoRoutine RightSide(Drivetrain drivetrain, Superstructure superstructure, Intake intake)
            throws IOException, ParseException {
        PathPlannerPath split1 = PathPlannerPath.fromChoreoTrajectory("RightSideAuto", 0);
        PathPlannerPath split2 = PathPlannerPath.fromChoreoTrajectory("RightSideAuto", 1);
        PathPlannerPath split3 = PathPlannerPath.fromChoreoTrajectory("RightScorePosition", 0);

        Pose2d startingPose = split1.getStartingHolonomicPose()
                .orElseThrow(() -> new IllegalStateException("Segment 0 has no starting holonomic pose"));

        Command command = Commands.sequence(
                intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.EXTENDED).withTimeout(0.5),

                Commands.deadline(
                        drivetrain.followPathCommand(split1),
                        intake.runRollersCommand()),
                drivetrain.followPathCommand(split2),
                drivetrain.followPathCommand(split3),

                Commands.waitSeconds(1.),
                Commands.sequence(
                        Commands.waitUntil(superstructure.isReadyToShoot),
                        superstructure.feedCommand())
                        .alongWith(intake.shuffleCommand())
                        .withTimeout(10));

        return new AutoRoutine("RightSide", command, List.of(split1), startingPose);
    }

    /**
     * Creates an autonomous routine that spins in place for 10 seconds and then,
     * using the gyro, determines the effective radius of the wheels for odometry
     * and prints it
     * 
     * @param drivetrain
     * @return the routine
     */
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

    /**
     * Creates an autonomous routine that simply targets the hub and shoots our
     * preloaded fuel
     * 
     * @param drivetrain
     * @param superstructure
     * @return the routine
     */
    public static AutoRoutine Shoot_Preloads(Superstructure superstructure) {
        Command command = Commands.deadline(
                superstructure.prepareHubScoreInPlaceCommand().withTimeout(10.0),
                Commands.sequence(
                        Commands.waitUntil(superstructure.isReadyToShoot),
                        superstructure.feedCommand()));
        return new AutoRoutine("Shoot_Preloads", command);
    }

    public static AutoRoutine Depot(Drivetrain drivetrain, Superstructure superstructure, Intake intake)
            throws IOException, ParseException {
        PathPlannerPath toDepot1 = PathPlannerPath.fromChoreoTrajectory("Depot", 0);
        PathPlannerPath toDepot2 = PathPlannerPath.fromChoreoTrajectory("Depot", 1);
        PathPlannerPath toShoot = PathPlannerPath.fromChoreoTrajectory("Depot", 2);
        PathPlannerPath toTrench = PathPlannerPath.fromChoreoTrajectory("Depot", 3);

        Pose2d startingPose = toDepot1.getStartingHolonomicPose().get();

        Command command = Commands.sequence(
                Commands.deadline(
                        drivetrain.followPathCommand(toDepot1),
                        intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.EXTENDED).asProxy()),
                drivetrain.followPathCommand(toDepot2),
                Commands.deadline(
                        drivetrain.followPathCommand(toShoot),
                        superstructure.prepareHubScoreInPlaceCommand(),
                        Commands.sequence(
                                Commands.waitUntil(superstructure.isReadyToShoot),
                                superstructure.feedCommand()))
                        .withTimeout(8.0),
                drivetrain.followPathCommand(toTrench));

        return new AutoRoutine("Depot", command, List.of(toDepot1, toDepot2, toShoot, toTrench), startingPose);
    }
}