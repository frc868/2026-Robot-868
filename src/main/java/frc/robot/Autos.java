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
    // break with drive to pose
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
                                .andThen(superstructure.feedCommand().alongWith(Commands.waitSeconds(10.0)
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
        PathPlannerPath toTrench1 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe", 1).mirrorPath();
        PathPlannerPath toIntakeAndScore2 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe", 2).mirrorPath();
        PathPlannerPath toTrench2 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe", 3).mirrorPath();

        Pose2d startingPose = toIntakeAndScore1.getStartingHolonomicPose().get();

        Command command = Commands.sequence( // TODO revert to having two separate paths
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

        return new AutoRoutine("One_Swipe_Right", command,
                List.of(toIntakeAndScore1), startingPose);
    }

    public static AutoRoutine One_Swipe_Left(Drivetrain drivetrain, Superstructure superstructure, Intake intake)
            throws IOException, ParseException {
        PathPlannerPath toIntakeAndScore1 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe", 0);
        PathPlannerPath toTrench1 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe", 1);
        PathPlannerPath toIntakeAndScore2 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe", 2);
        PathPlannerPath toTrench2 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe", 3);

        Pose2d startingPose = toIntakeAndScore1.getStartingHolonomicPose().get();

        Command command = Commands.sequence( // TODO revert to having two separate paths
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

        return new AutoRoutine("One_Swipe_Left", command,
                List.of(toIntakeAndScore1), startingPose);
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
    public static AutoRoutine Shoot_Preloads(Drivetrain drivetrain, Superstructure superstructure) {
        Command command = Commands.parallel(
                superstructure.prepareHubScoreInPlaceCommand().withTimeout(8.0),
                Commands.sequence(
                        Commands.waitSeconds(1.0),
                        superstructure.feedCommand().withTimeout(7.0)));
        return new AutoRoutine("Shoot_Preloads", command);
    }

    public static AutoRoutine LeftSideTwoCenter(Drivetrain drivetrain, Superstructure superstructure, Intake intake)
            throws IOException, ParseException {
        PathPlannerPath startToCenter1 = PathPlannerPath.fromChoreoTrajectory("LeftSideThreeCenter", 0);
        PathPlannerPath centerToScore1 = PathPlannerPath.fromChoreoTrajectory("LeftSideThreeCenter", 1);
        PathPlannerPath score1Center2 = PathPlannerPath.fromChoreoTrajectory("LeftSideThreeCenter", 2);

        Pose2d startingPose = startToCenter1.getStartingHolonomicPose()
                .orElseThrow(() -> new IllegalStateException(
                        "Segment 0 has no starting holonomic pose"));

        Command command = Commands.sequence(
                intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.EXTENDED).withTimeout(0.3),
                Commands.deadline(
                        Commands.sequence(
                                drivetrain.followPathCommand(startToCenter1),
                                drivetrain.followPathCommand(centerToScore1)),
                        intake.runRollersCommand()),
                Commands.sequence(
                        Commands.waitUntil(superstructure.isReadyToShoot),
                        superstructure.feedCommand())
                        .alongWith(Commands.waitSeconds(1.2).andThen(intake.shuffleCommand()))
                        .withTimeout(4),
                Commands.deadline(
                        drivetrain.followPathCommand(score1Center2),
                        intake.runRollersCommand()),
                Commands.sequence(
                        Commands.waitUntil(superstructure.isReadyToShoot),
                        superstructure.feedCommand())
                        .alongWith(Commands.waitSeconds(1.5).andThen(intake.shuffleCommand()))
                        .withTimeout(5));

        return new AutoRoutine("LeftSideTwoCenter", command, List.of(startToCenter1, centerToScore1, score1Center2),
                startingPose);

    }

    public static AutoRoutine HPS_Dub_Swipe(Drivetrain drivetrain, Superstructure superstructure, Intake intake,
            ShooterHood shooterHood) throws IOException, ParseException {
        PathPlannerPath pathStartToNeutralHPSetup = PathPlannerPath.fromChoreoTrajectory("Blue_HPS_2_Swipe", 0);
        PathPlannerPath pathNeutralHPSetupToNeutralHPIntake = PathPlannerPath.fromChoreoTrajectory(
                "Blue_HPS_2_Swipe",
                1);
        PathPlannerPath pathNeutralHPIntakeToShootHPS = PathPlannerPath.fromChoreoTrajectory("Blue_HPS_2_Swipe",
                2);
        PathPlannerPath pathShootHPSToSecondNeutralHPS = PathPlannerPath
                .fromChoreoTrajectory("Blue_HPS_2_Swipe", 3);
        PathPlannerPath pathSecondNeutralHPSToShootHPS = PathPlannerPath
                .fromChoreoTrajectory("Blue_HPS_2_Swipe", 4);
        PathPlannerPath pathShootHPSToHPSPos = PathPlannerPath.fromChoreoTrajectory("Blue_HPS_2_Swipe", 5);
        PathPlannerPath pathHPSPosToHPNewClimb = PathPlannerPath.fromChoreoTrajectory("Blue_HPS_2_Swipe", 6);
        Pose2d startingPose = pathStartToNeutralHPSetup.getStartingHolonomicPose().get();

        Command command = Commands.sequence(
                // Moves intake out and move robot to neutral zone where we have a good angle to
                // intake balls from center
                drivetrain.followPathCommand(pathStartToNeutralHPSetup)
                        .alongWith(
                                Commands.waitSeconds(0.4).andThen(
                                        intake.moveToPositionCommand(
                                                () -> Intake.Constants.LINEAR.POSITION.EXTENDED)),
                                // Intakes balls from center
                                drivetrain.followPathCommand(
                                        pathNeutralHPSetupToNeutralHPIntake)),
                // Goes back under trench on HP side and shoots intaken balls
                drivetrain.followPathCommand(pathNeutralHPIntakeToShootHPS),
                superstructure.prepareHubScoreInPlaceCommand()
                        .andThen(superstructure.prepareHubScoreInPlaceCommand()
                                .alongWith(superstructure.feedCommand()))
                        .withTimeout(3),
                // Stows hood and goes back to intake more balls from center
                shooterHood.moveToPositionCommand(() -> ShooterHood.Constants.POSITION.STOW)
                        .andThen(drivetrain.followPathCommand(pathShootHPSToSecondNeutralHPS)),
                // Drives back to shooting position and shoots intaken balls
                drivetrain.followPathCommand(pathSecondNeutralHPSToShootHPS),
                superstructure.prepareHubScoreInPlaceCommand()
                        .andThen(superstructure.prepareHubScoreInPlaceCommand()
                                .alongWith(superstructure.feedCommand()))
                        .withTimeout(3),
                // Drives to hp station shooting position and shoots intaken balls from hp
                drivetrain.followPathCommand(pathShootHPSToHPSPos),
                superstructure.prepareHubScoreInPlaceCommand()
                        .andThen(superstructure.prepareHubScoreInPlaceCommand()
                                .alongWith(superstructure.feedCommand()))
                        .withTimeout(2),
                // Slowly moves intake in while shooting balls at the hp station
                superstructure.prepareHubScoreInPlaceCommand()
                        .andThen(superstructure.prepareHubScoreInPlaceCommand()
                                .alongWith(superstructure.feedCommand())
                                .alongWith(intake.shuffleCommand().withTimeout(3.0)
                                        .andThen(
                                                intake.moveToPositionCommand(
                                                        () -> Intake.Constants.LINEAR.POSITION.STOW))))
                        .withTimeout(5),
                // Moves to HP climbing position
                Commands.waitSeconds(0.2)
                        .andThen(drivetrain.followPathCommand(pathHPSPosToHPNewClimb)));

        return new AutoRoutine("HPS_Dub_Swipe", command,
                List.of(pathStartToNeutralHPSetup, pathNeutralHPSetupToNeutralHPIntake,
                        pathNeutralHPIntakeToShootHPS,
                        pathShootHPSToSecondNeutralHPS, pathSecondNeutralHPSToShootHPS,
                        pathShootHPSToHPSPos,
                        pathHPSPosToHPNewClimb),
                startingPose);
    }

    public static AutoRoutine Depot_Dub_Swipe(Drivetrain drivetrain, Superstructure superstructure, Intake intake,
            ShooterHood shooterHood) throws IOException, ParseException {
        PathPlannerPath pathStartToNeutralDepotSetup = PathPlannerPath
                .fromChoreoTrajectory("Blue_Depot_2_Swipe", 0);
        PathPlannerPath pathNeutralDepotSetupToNeutralDepotIntake = PathPlannerPath.fromChoreoTrajectory(
                "Blue_Depot_2_Swipe",
                1);
        PathPlannerPath pathNeutralDepotIntakeToTrenchPrep = PathPlannerPath.fromChoreoTrajectory(
                "Blue_Depot_2_Swipe",
                2);
        PathPlannerPath pathTrenchPrepToShootDepot = PathPlannerPath.fromChoreoTrajectory("Blue_Depot_2_Swipe",
                3);
        PathPlannerPath pathShootDepotToDepotStartPos = PathPlannerPath
                .fromChoreoTrajectory("Blue_Depot_2_Swipe", 4);
        PathPlannerPath pathDepotStartPosToDepotEndPos = PathPlannerPath
                .fromChoreoTrajectory("Blue_Depot_2_Swipe", 5);
        PathPlannerPath pathDepotEndPosToStart = PathPlannerPath.fromChoreoTrajectory("Blue_Depot_2_Swipe", 6);
        PathPlannerPath pathStartToDepotSecondNeutralSetup = PathPlannerPath.fromChoreoTrajectory(
                "Blue_Depot_2_Swipe",
                7);
        PathPlannerPath pathSecondNeutralSetupToSecondNeutralIntake = PathPlannerPath
                .fromChoreoTrajectory("Blue_Depot_2_Swipe", 8);
        PathPlannerPath pathSecondNeutralIntakeToTrenchPrep = PathPlannerPath.fromChoreoTrajectory(
                "Blue_Depot_2_Swipe",
                9);
        PathPlannerPath pathTrenchPrepToShootDepot2 = PathPlannerPath
                .fromChoreoTrajectory("Blue_Depot_2_Swipe", 10);
        Pose2d startingPose = pathStartToNeutralDepotSetup.getStartingHolonomicPose().get();

        Command command = Commands.sequence(
                // Moves intake out and move robot to neutral zone where we have a good angle to
                // intake balls from center
                Commands.waitSeconds(0.2),
                drivetrain.followPathCommand(pathStartToNeutralDepotSetup)
                        .alongWith(
                                Commands.waitSeconds(0.8).andThen(
                                        intake.moveToPositionCommand(
                                                () -> Intake.Constants.LINEAR.POSITION.EXTENDED)
                                                .withTimeout(1.0))),
                // Intakes balls from center
                drivetrain.followPathCommand(pathNeutralDepotSetupToNeutralDepotIntake),
                // Goes back under trench on HP side and shoots intaken balls
                drivetrain.followPathCommand(pathNeutralDepotIntakeToTrenchPrep),
                drivetrain.followPathCommand(pathTrenchPrepToShootDepot),
                superstructure.prepareHubScoreInPlaceCommand()
                        .andThen(superstructure.prepareHubScoreInPlaceCommand()
                                .alongWith(superstructure.feedCommand()))
                        .withTimeout(3),
                // Goes to depot to grab more balls and shoots them
                drivetrain.followPathCommand(pathShootDepotToDepotStartPos),
                Commands.waitSeconds(0.2)
                        .andThen(drivetrain.followPathCommand(pathDepotStartPosToDepotEndPos)),
                superstructure.prepareHubScoreInPlaceCommand()
                        .andThen(superstructure.prepareHubScoreInPlaceCommand().alongWith(
                                superstructure.feedCommand(),
                                intake.shuffleCommand().withTimeout(3.0).andThen(
                                        intake.moveToPositionCommand(
                                                () -> Intake.Constants.LINEAR.POSITION.STOW))))
                        .withTimeout(5),
                // Drives to neutral zone and intake more balls
                drivetrain.followPathCommand(pathDepotEndPosToStart),
                drivetrain.followPathCommand(pathStartToDepotSecondNeutralSetup)
                        .alongWith(Commands.waitSeconds(0.4).andThen(
                                intake.moveToPositionCommand(
                                        () -> Intake.Constants.LINEAR.POSITION.EXTENDED)
                                        .withTimeout(1.0))),
                // Drives back to neutral and intakes balls, then brings them back under trench
                // to shoot
                drivetrain.followPathCommand(pathSecondNeutralSetupToSecondNeutralIntake),
                drivetrain.followPathCommand(pathSecondNeutralIntakeToTrenchPrep),
                drivetrain.followPathCommand(pathTrenchPrepToShootDepot2),
                // Slowly moves intake in while shooting balls
                superstructure.prepareHubScoreInPlaceCommand()
                        .andThen(superstructure.prepareHubScoreInPlaceCommand().alongWith(
                                superstructure.feedCommand(),
                                intake.shuffleCommand().withTimeout(3.0).andThen(
                                        intake.moveToPositionCommand(
                                                () -> Intake.Constants.LINEAR.POSITION.STOW))))
                        .withTimeout(5));

        return new AutoRoutine("Depot_Dub_Swipe", command,
                List.of(pathStartToNeutralDepotSetup, pathNeutralDepotSetupToNeutralDepotIntake,
                        pathNeutralDepotIntakeToTrenchPrep,
                        pathTrenchPrepToShootDepot, pathShootDepotToDepotStartPos,
                        pathDepotStartPosToDepotEndPos,
                        pathDepotEndPosToStart,
                        pathStartToDepotSecondNeutralSetup,
                        pathSecondNeutralSetupToSecondNeutralIntake,
                        pathSecondNeutralIntakeToTrenchPrep, pathTrenchPrepToShootDepot2),
                startingPose);
    }

    public static AutoRoutine LeftSideTwoTrench(Drivetrain drivetrain, Superstructure superstructure, Intake intake)
            throws IOException, ParseException {
        PathPlannerPath split1 = PathPlannerPath.fromChoreoTrajectory("LeftSideTrench", 0);
        PathPlannerPath split2 = PathPlannerPath.fromChoreoTrajectory("LeftSideTrench", 1);

        Pose2d startingPose = split1.getStartingHolonomicPose()
                .orElseThrow(() -> new IllegalStateException("Segment 0 has no starting holonomic pose"));

        Command command = Commands.sequence(
                intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.EXTENDED).withTimeout(0.5),
                Commands.deadline(
                        drivetrain.followPathCommand(split1),
                        intake.runRollersCommand()),
                Commands.sequence(
                        Commands.waitUntil(superstructure.isReadyToShoot),
                        superstructure.feedCommand())
                        .alongWith(Commands.waitSeconds(1.2)
                                .andThen(intake.shuffleCommand()))
                        .withTimeout(4),
                Commands.deadline(
                        Commands.sequence(
                                drivetrain.followPathCommand(split2)),
                        intake.runRollersCommand()),
                Commands.sequence(
                        Commands.waitUntil(superstructure.isReadyToShoot),
                        superstructure.feedCommand())
                        .alongWith(Commands.waitSeconds(1.5)
                                .andThen(intake.shuffleCommand()))
                        .withTimeout(5));

        return new AutoRoutine("LeftSideTwoTrench", command, List.of(split1, split2), startingPose);
    }

    public static AutoRoutine Depot(Drivetrain drivetrain, Superstructure superstructure, Intake intake)
            throws IOException, ParseException {
        PathPlannerPath toDepot1 = PathPlannerPath.fromChoreoTrajectory("Depot", 0);
        PathPlannerPath toDepot2 = PathPlannerPath.fromChoreoTrajectory("Depot", 1);
        PathPlannerPath toShoot = PathPlannerPath.fromChoreoTrajectory("Depot", 2);
        PathPlannerPath toTrench = PathPlannerPath.fromChoreoTrajectory("Depot", 3);

        Pose2d startingPose = toDepot1.getStartingHolonomicPose().get();

        Command command = Commands.sequence(
                Commands.parallel(
                        drivetrain.followPathCommand(toDepot1),
                        intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.EXTENDED)),
                drivetrain.followPathCommand(toDepot2),
                Commands.parallel(
                        drivetrain.followPathCommand(toShoot),
                        superstructure.prepareHubScoreInPlaceCommand(),
                        Commands.sequence(
                                Commands.waitSeconds(1.5),
                                superstructure.feedCommand()))
                        .withTimeout(8.0),
                drivetrain.followPathCommand(toTrench));

        return new AutoRoutine("Depot", command, List.of(toDepot1, toDepot2, toShoot, toTrench), startingPose);
    }

    public static AutoRoutine Depot_NeutralPass(Drivetrain drivetrain, Superstructure superstructure, Intake intake)
            throws IOException, ParseException {
        PathPlannerPath toDepot1 = PathPlannerPath.fromChoreoTrajectory("Depot_NeutralPass", 0);
        PathPlannerPath toDepot2 = PathPlannerPath.fromChoreoTrajectory("Depot_NeutralPass", 1);
        PathPlannerPath toShoot = PathPlannerPath.fromChoreoTrajectory("Depot_NeutralPass", 2);
        PathPlannerPath toPass = PathPlannerPath.fromChoreoTrajectory("Depot_NeutralPass", 3);

        Pose2d startingPose = toDepot1.getStartingHolonomicPose().get();

        Command command = Commands.sequence(
                Commands.parallel(
                        drivetrain.followPathCommand(toDepot1),
                        intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.EXTENDED)),
                drivetrain.followPathCommand(toDepot2),
                Commands.parallel(
                        drivetrain.followPathCommand(toShoot),
                        superstructure.prepareHubScoreInPlaceCommand(),
                        Commands.sequence(
                                Commands.waitSeconds(1.5),
                                superstructure.feedCommand()))
                        .withTimeout(6.0),
                drivetrain.followPathCommand(toPass),
                Commands.parallel(
                        superstructure.preparePassingInPlaceCommand(),
                        Commands.sequence(
                                Commands.waitSeconds(1.0),
                                superstructure.feedCommand()))
                        .withTimeout(12.0));

        return new AutoRoutine("Depot_NeutralPass", command, List.of(toDepot1, toDepot2, toShoot, toPass),
                startingPose);
    }

    public static AutoRoutine Depot_Neutral_BumpShoot(Drivetrain drivetrain, Superstructure superstructure,
            Intake intake) throws IOException, ParseException {
        PathPlannerPath toDepot1 = PathPlannerPath.fromChoreoTrajectory("Depot_NeutralPass", 0);
        PathPlannerPath toDepot2 = PathPlannerPath.fromChoreoTrajectory("Depot_NeutralPass", 1);
        PathPlannerPath toShoot = PathPlannerPath.fromChoreoTrajectory("Depot_NeutralPass", 2);
        PathPlannerPath toNeutralAndShoot = PathPlannerPath.fromChoreoTrajectory("Depot_NeutralPass", 3);

        Pose2d startingPose = toDepot1.getStartingHolonomicPose().get();

        Command command = Commands.sequence(
                Commands.parallel(
                        drivetrain.followPathCommand(toDepot1),
                        intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.EXTENDED)),
                drivetrain.followPathCommand(toDepot2),
                Commands.parallel(
                        drivetrain.followPathCommand(toShoot),
                        superstructure.prepareHubScoreInPlaceCommand(),
                        Commands.sequence(
                                Commands.waitSeconds(1.5),
                                superstructure.feedCommand()))
                        .withTimeout(4.0),
                drivetrain.followPathCommand(toNeutralAndShoot),
                Commands.parallel(
                        superstructure.prepareHubScoreInPlaceCommand(),
                        Commands.sequence(
                                Commands.waitSeconds(1.0),
                                superstructure.feedCommand()))
                        .withTimeout(8.0));

        return new AutoRoutine("Depot_Neutral_BumpShoot", command,
                List.of(toDepot1, toDepot2, toShoot, toNeutralAndShoot), startingPose);
    }

}