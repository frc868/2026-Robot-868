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
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.FieldConstants;
import frc.robot.subsystems.*;

public class Autos {
    /**
     * Rotates a given pose to red alliance only if this is the alliance of the
     * robot
     * 
     * @param original the pose to rotate if necessary
     * @return if on blue, the original pose, otherwise the rotated pose
     */
    public static Pose2d rotateBluePoseIfNecessary(Pose2d original) {
        return Utils.shouldFlipValueToRed()
                ? Reflector.rotatePoseAcrossField(original, FieldConstants.FIELD_LENGTH.in(Meters),
                        FieldConstants.FIELD_WIDTH.in(Meters))
                : original;
    }

    public static AutoRoutine Two_Swipe_Left_Trench(Drivetrain drivetrain, Superstructure superstructure, Intake intake,
            ShooterHood shooterHood) throws IOException, ParseException {
        PathPlannerPath intaking1 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe_Trench", 0);
        PathPlannerPath underTrench1 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe_Trench", 1);
        PathPlannerPath intaking2 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe_Trench", 2);
        PathPlannerPath underTrench2 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe_Trench", 3);

        Pose2d startingPose = intaking1.getStartingHolonomicPose().get();

        Command command = Commands.sequence(
                // go intake
                Commands.deadline(
                        drivetrain.followPathCommand(intaking1).withTimeout(4.5),
                        Commands.waitSeconds(0.5).andThen(intake.moveToPositionCommand(
                                () -> Intake.Constants.LINEAR.POSITION.EXTENDED).asProxy())),
                // drive under trench
                drivetrain.driveToPoseUntilAtGoalCommand(
                        () -> rotateBluePoseIfNecessary(underTrench1.getStartingHolonomicPose().get())),
                drivetrain.followPathCommand(underTrench1),
                // shoot
                Commands.parallel(
                        superstructure.hubScoreOnTheMoveWhileReadyCommand().withTimeout(6.0),
                        drivetrain.driveToPoseUntilAtGoalCommand(
                                () -> rotateBluePoseIfNecessary(intaking2.getStartingHolonomicPose().get()))),
                // go intake again
                Commands.waitUntil(shooterHood.isStowed),
                drivetrain.followPathCommand(intaking2),
                // drive under trench
                drivetrain.driveToPoseUntilAtGoalCommand(
                        () -> rotateBluePoseIfNecessary(underTrench2.getStartingHolonomicPose().get())),
                drivetrain.followPathCommand(underTrench2),
                // shoot
                superstructure.hubScoreOnTheMoveWhileReadyCommand());

        return new AutoRoutine("Two Swipe Left Trench", command,
                List.of(intaking1, underTrench1, intaking2, underTrench2), startingPose);
    }

    public static AutoRoutine Two_Swipe_Right_Trench(Drivetrain drivetrain, Superstructure superstructure,
            Intake intake,
            ShooterHood shooterHood) throws IOException, ParseException {
        PathPlannerPath intaking1 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe_Trench", 0).mirrorPath();
        PathPlannerPath underTrench1 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe_Trench", 1).mirrorPath();
        PathPlannerPath intaking2 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe_Trench", 2).mirrorPath();
        PathPlannerPath underTrench2 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe_Trench", 3).mirrorPath();

        Pose2d startingPose = intaking1.getStartingHolonomicPose().get();

        Command command = Commands.sequence(
                // go intake
                Commands.deadline(
                        drivetrain.followPathCommand(intaking1),
                        Commands.waitSeconds(0.5).andThen(intake.moveToPositionCommand(
                                () -> Intake.Constants.LINEAR.POSITION.EXTENDED).asProxy())),
                // drive under trench
                drivetrain.driveToPoseUntilAtGoalCommand(
                        () -> rotateBluePoseIfNecessary(underTrench1.getStartingHolonomicPose().get())),
                drivetrain.followPathCommand(underTrench2),
                // shoot
                Commands.parallel(
                        superstructure.hubScoreOnTheMoveWhileReadyCommand().withTimeout(6.0),
                        drivetrain.driveToPoseUntilAtGoalCommand(
                                () -> rotateBluePoseIfNecessary(intaking2.getStartingHolonomicPose().get()))),
                // go intake again
                Commands.waitUntil(shooterHood.isStowed),
                drivetrain.followPathCommand(intaking2),
                // drive under trench
                drivetrain.driveToPoseUntilAtGoalCommand(
                        () -> rotateBluePoseIfNecessary(underTrench2.getStartingHolonomicPose().get())),
                drivetrain.followPathCommand(underTrench2),
                // shoot
                superstructure.hubScoreOnTheMoveWhileReadyCommand());

        return new AutoRoutine("Two Swipe Right Trench", command,
                List.of(intaking1, underTrench1, intaking2, underTrench2), startingPose);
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
     * @throws ParseException if the JSON cannot be parsed
     */
    public static AutoRoutine Two_Swipe_Left_Bump(Drivetrain drivetrain, Superstructure superstructure, Intake intake,
            ShooterHood shooterHood, Turret turret) throws IOException, ParseException {
        PathPlannerPath intaking1 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe_Bump", 0);
        PathPlannerPath overBump1 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe_Bump", 1);
        PathPlannerPath scoring1 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe_Bump", 2);
        PathPlannerPath intaking2 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe_Bump", 3);
        PathPlannerPath overBump2 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe_Bump", 4);

        Pose2d startingPose = intaking1.getStartingHolonomicPose().get();

        Command command = Commands.sequence(
                // drive out, extend intake, begin intaking Fuel, and come back over bump
                Commands.deadline(
                        drivetrain.followPathCommand(intaking1),
                        intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.EXTENDED).asProxy(),
                        turret.moveToPositionCommand(() -> Turret.Constants.POSITION.MIN).asProxy()),
                drivetrain.driveToPoseUntilAtGoalCommand(
                        () -> rotateBluePoseIfNecessary(overBump1.getStartingHolonomicPose().get())),
                // slowly move back to trench while scoring
                drivetrain.followPathCommand(overBump1),
                Commands.deadline(
                        drivetrain.followPathCommand(scoring1),
                        superstructure.hubScoreOnTheMoveWhileReadyCommand(),
                        intake.shuffleCommand()),
                drivetrain.driveToPoseUntilAtGoalCommand(
                        () -> rotateBluePoseIfNecessary(intaking2.getStartingHolonomicPose().get())),
                // intake before coming back over bump
                Commands.waitUntil(shooterHood.isStowed),
                drivetrain.followPathCommand(intaking2),
                drivetrain.driveToPoseUntilAtGoalCommand(
                        () -> rotateBluePoseIfNecessary(overBump2.getStartingHolonomicPose().get())),
                drivetrain.followPathCommand(overBump2),
                // score in place
                superstructure.hubScoreOnTheMoveWhileReadyCommand().alongWith(intake.shuffleCommand()));

        return new AutoRoutine("Two Swipe Left Bump", command,
                List.of(intaking1, overBump1, scoring1, intaking2, overBump2), startingPose);
    }

    /**
     * Creates an autonomous routine that begins in the right trench, moves to
     * intake from center, comes back over the bump, scores while moving back to
     * trench, and then repeats. Ends by moving to neutral to prepare for transition
     * 
     * @param drivetrain
     * @param superstructure
     * @param intake
     * @return the routine
     * @throws IOException    if the file cannot be read
     * @throws ParseException if the JSON cannot be parsed
     */
    public static AutoRoutine Two_Swipe_Right_Bump(Drivetrain drivetrain, Superstructure superstructure, Intake intake,
            ShooterHood shooterHood, Turret turret) throws IOException, ParseException {
        PathPlannerPath intaking1 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe_Bump", 0).mirrorPath();
        PathPlannerPath overBump1 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe_Bump", 1).mirrorPath();
        PathPlannerPath scoring1 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe_Bump", 2).mirrorPath();
        PathPlannerPath intaking2 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe_Bump", 3).mirrorPath();
        PathPlannerPath overBump2 = PathPlannerPath.fromChoreoTrajectory("Neutral_TwoSwipe_Bump", 4).mirrorPath();

        Pose2d startingPose = intaking1.getStartingHolonomicPose().get();

        Command command = Commands.sequence(
                // drive out, extend intake, begin intaking Fuel, and come back over bump
                Commands.deadline(
                        drivetrain.followPathCommand(intaking1),
                        intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.EXTENDED).asProxy(),
                        turret.moveToPositionCommand(() -> Turret.Constants.POSITION.MIN).asProxy()),
                drivetrain.driveToPoseUntilAtGoalCommand(
                        () -> rotateBluePoseIfNecessary(overBump1.getStartingHolonomicPose().get())),
                // slowly move back to trench while scoring
                drivetrain.followPathCommand(overBump1),
                Commands.deadline(
                        drivetrain.followPathCommand(scoring1),
                        superstructure.hubScoreOnTheMoveWhileReadyCommand(),
                        intake.shuffleCommand()),
                drivetrain.driveToPoseUntilAtGoalCommand(
                        () -> rotateBluePoseIfNecessary(intaking2.getStartingHolonomicPose().get())),
                // intake before coming back over bump
                Commands.waitUntil(shooterHood.isStowed),
                drivetrain.followPathCommand(intaking2),
                drivetrain.driveToPoseUntilAtGoalCommand(
                        () -> rotateBluePoseIfNecessary(overBump2.getStartingHolonomicPose().get())),
                drivetrain.followPathCommand(overBump2),
                // score in place
                superstructure.hubScoreOnTheMoveWhileReadyCommand().alongWith(intake.shuffleCommand()));

        return new AutoRoutine("Two Swipe Right Bump", command,
                List.of(intaking1, overBump1, scoring1, intaking2, overBump2), startingPose);
    }

    public static AutoRoutine One_Swipe_Left_Depot(Drivetrain drivetrain, Superstructure superstructure, Intake intake)
            throws IOException, ParseException {
        PathPlannerPath toIntake = PathPlannerPath.fromChoreoTrajectory("Neutral_OneSwipe_Depot", 0);
        PathPlannerPath overBump = PathPlannerPath.fromChoreoTrajectory("Neutral_OneSwipe_Depot", 1);
        PathPlannerPath toDepot = PathPlannerPath.fromChoreoTrajectory("Neutral_OneSwipe_Depot", 2);

        Pose2d startingPose = toIntake.getStartingHolonomicPose().get();

        Pose2d afterDepot = new Pose2d(Meters.of(0.4594953680038452), Meters.of(6.680494785308838),
                new Rotation2d(Degrees.of(90)));

        Command command = Commands.sequence(
                // go intake and come over bump
                Commands.deadline(
                        Commands.sequence(
                                drivetrain.followPathCommand(toIntake),
                                drivetrain.driveToPoseUntilAtGoalCommand(
                                        () -> rotateBluePoseIfNecessary(overBump.getStartingHolonomicPose().get()))),
                        Commands.waitSeconds(0.5).andThen(intake.moveToPositionCommand(
                                () -> Intake.Constants.LINEAR.POSITION.EXTENDED).asProxy())),
                drivetrain.followPathCommand(overBump),
                // go to depot and shoot
                Commands.parallel(
                        Commands.sequence(
                                drivetrain.driveToPoseUntilAtGoalCommand(
                                        () -> rotateBluePoseIfNecessary(toDepot.getStartingHolonomicPose().get())),
                                drivetrain.followPathCommand(toDepot),
                                drivetrain.driveToPoseUntilAtGoalCommand(() -> rotateBluePoseIfNecessary(afterDepot))),
                        superstructure.hubScoreOnTheMoveWhileReadyCommand(),
                        Commands.waitSeconds(12.0).andThen(intake
                                .moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.SHUFFLE).asProxy())));

        return new AutoRoutine("One Swipe Left Depot", command, List.of(toIntake, overBump, toDepot), startingPose);
    }

    public static AutoRoutine One_Swipe_Left(Drivetrain drivetrain, Superstructure superstructure, Intake intake)
            throws IOException, ParseException {
        PathPlannerPath toIntake = PathPlannerPath.fromChoreoTrajectory("Neutral_OneSwipe", 0);
        PathPlannerPath overBump = PathPlannerPath.fromChoreoTrajectory("Neutral_OneSwipe", 1);
        PathPlannerPath toNeutral = PathPlannerPath.fromChoreoTrajectory("Neutral_OneSwipe", 2);

        Pose2d startingPose = toIntake.getStartingHolonomicPose().get();

        Command command = Commands.sequence(
                // go intake and come over bump
                Commands.deadline(
                        drivetrain.followPathCommand(toIntake),
                        Commands.waitSeconds(0.5).andThen(intake.moveToPositionCommand(
                                () -> Intake.Constants.LINEAR.POSITION.EXTENDED).asProxy())),
                drivetrain.driveToPoseUntilAtGoalCommand(
                        () -> rotateBluePoseIfNecessary(overBump.getStartingHolonomicPose().get())),
                drivetrain.followPathCommand(overBump),
                // shoot
                Commands.parallel(
                        superstructure.hubScoreOnTheMoveWhileReadyCommand()
                                .alongWith(Commands.waitSeconds(3.0).andThen(intake.shuffleCommand().asProxy()))
                                .withTimeout(12.75),
                        drivetrain.driveToPoseUntilAtGoalCommand(
                                () -> rotateBluePoseIfNecessary(toNeutral.getStartingHolonomicPose().get()))),
                drivetrain.followPathCommand(toNeutral));

        return new AutoRoutine("One Swipe Left", command, List.of(toIntake, overBump, toNeutral), startingPose);
    }

    public static AutoRoutine One_Swipe_Right(Drivetrain drivetrain, Superstructure superstructure, Intake intake)
            throws IOException, ParseException {
        PathPlannerPath toIntake = PathPlannerPath.fromChoreoTrajectory("Neutral_OneSwipe", 0)
                .mirrorPath();
        PathPlannerPath overBump = PathPlannerPath.fromChoreoTrajectory("Neutral_OneSwipe", 1).mirrorPath();
        PathPlannerPath toNeutral = PathPlannerPath.fromChoreoTrajectory("Neutral_OneSwipe", 2).mirrorPath();

        Pose2d startingPose = toIntake.getStartingHolonomicPose().get();

        Command command = Commands.sequence(
                // go intake and come over bump
                Commands.deadline(
                        drivetrain.followPathCommand(toIntake),
                        Commands.waitSeconds(0.5).andThen(intake.moveToPositionCommand(
                                () -> Intake.Constants.LINEAR.POSITION.EXTENDED).asProxy())),
                drivetrain.driveToPoseUntilAtGoalCommand(
                        () -> rotateBluePoseIfNecessary(overBump.getStartingHolonomicPose().get())),
                drivetrain.followPathCommand(overBump),
                // shoot
                Commands.parallel(
                        superstructure.hubScoreOnTheMoveWhileReadyCommand()
                                .alongWith(Commands.waitSeconds(3.0).andThen(intake.shuffleCommand().asProxy()))
                                .withTimeout(12.75),
                        drivetrain.driveToPoseUntilAtGoalCommand(
                                () -> rotateBluePoseIfNecessary(toNeutral.getStartingHolonomicPose().get()))),
                drivetrain.followPathCommand(toNeutral));

        return new AutoRoutine("One Swipe Right", command, List.of(toIntake, overBump, toNeutral), startingPose);
    }

    public static AutoRoutine One_Swipe_Left_Depot_OOTW_Neutral(Drivetrain drivetrain, Superstructure superstructure,
            Intake intake, Time delay) throws IOException, ParseException {
        PathPlannerPath toIntake = PathPlannerPath.fromChoreoTrajectory("Neutral_OneSwipe_Depot_OOTW", 0);
        PathPlannerPath overBump = PathPlannerPath.fromChoreoTrajectory("Neutral_OneSwipe_Depot_OOTW", 1);
        PathPlannerPath toDepot = PathPlannerPath.fromChoreoTrajectory("Neutral_OneSwipe_Depot_OOTW", 2);
        PathPlannerPath toNeutral = PathPlannerPath.fromChoreoTrajectory("Depot_Out", 0);

        Timer timer = new Timer();

        Pose2d startingPose = toIntake.getStartingHolonomicPose().get();

        Pose2d afterDepot = new Pose2d(Meters.of(0.4594953680038452), Meters.of(6.680494785308838),
                new Rotation2d(Degrees.of(90)));

        Command command = Commands.sequence(
                Commands.waitTime(delay).alongWith(Commands.runOnce(() -> {
                    timer.reset();
                    timer.start();
                })),
                // go intake and come over bump
                Commands.deadline(
                        drivetrain.followPathCommand(toIntake),
                        intake.moveToPositionCommand(
                                () -> Intake.Constants.LINEAR.POSITION.EXTENDED).asProxy()),
                drivetrain.driveToPoseUntilAtGoalCommand(
                        () -> rotateBluePoseIfNecessary(overBump.getStartingHolonomicPose().get())),
                drivetrain.followPathCommand(overBump),
                // go to depot and shoot
                Commands.parallel(
                        Commands.sequence(
                                drivetrain.driveToPoseUntilAtGoalCommand(
                                        () -> rotateBluePoseIfNecessary(toDepot.getStartingHolonomicPose().get())),
                                drivetrain.followPathCommand(toDepot),
                                drivetrain.driveToPoseUntilAtGoalCommand(() -> rotateBluePoseIfNecessary(
                                        afterDepot)),
                                intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.SHUFFLE).asProxy()),
                        superstructure.hubScoreOnTheMoveWhileReadyCommand()).until(() -> timer.get() > 15.0),
                drivetrain.followPathCommand(toNeutral));

        return new AutoRoutine("One Swipe Left Depot OOTW " + delay.in(Seconds) + "s Neutral", command,
                List.of(toIntake, overBump, toDepot, toNeutral),
                startingPose);
    }

    public static AutoRoutine One_Swipe_Left_Depot_OOTW(Drivetrain drivetrain, Superstructure superstructure,
            Intake intake, Time delay) throws IOException, ParseException {
        PathPlannerPath toIntake = PathPlannerPath.fromChoreoTrajectory("Neutral_OneSwipe_Depot_OOTW", 0);
        PathPlannerPath overBump = PathPlannerPath.fromChoreoTrajectory("Neutral_OneSwipe_Depot_OOTW", 1);
        PathPlannerPath toDepot = PathPlannerPath.fromChoreoTrajectory("Neutral_OneSwipe_Depot_OOTW", 2);

        Pose2d startingPose = toIntake.getStartingHolonomicPose().get();

        Pose2d afterDepot = new Pose2d(Meters.of(0.4594953680038452), Meters.of(6.680494785308838),
                new Rotation2d(Degrees.of(90)));

        Command command = Commands.sequence(
                Commands.waitTime(delay),
                // go intake and come over bump
                Commands.deadline(
                        drivetrain.followPathCommand(toIntake),
                        intake.moveToPositionCommand(
                                () -> Intake.Constants.LINEAR.POSITION.EXTENDED).asProxy()),
                drivetrain.driveToPoseUntilAtGoalCommand(
                        () -> rotateBluePoseIfNecessary(overBump.getStartingHolonomicPose().get())),
                drivetrain.followPathCommand(overBump),
                drivetrain.driveToPoseUntilAtGoalCommand(
                        () -> rotateBluePoseIfNecessary(toDepot.getStartingHolonomicPose().get())),
                drivetrain.followPathCommand(toDepot),
                Commands.waitSeconds(5.0).deadlineFor(superstructure.hubScoreOnTheMoveWhileReadyCommand()),
                drivetrain.driveToPoseUntilAtGoalCommand(() -> rotateBluePoseIfNecessary(
                        afterDepot)).deadlineFor(superstructure.prepareHubScoreOnTheMoveCommand()),
                superstructure.hubScoreOnTheMoveWhileReadyCommand().alongWith(intake.shuffleCommand()));

        return new AutoRoutine("One Swipe Left Depot OOTW " + delay.in(Seconds) + "s", command,
                List.of(toIntake, overBump, toDepot), startingPose);
    }

    public static AutoRoutine One_Swipe_Left_OOTW(Drivetrain drivetrain, Superstructure superstructure, Intake intake,
            ShooterHood shooterHood, Time delay) throws IOException, ParseException {
        PathPlannerPath toIntake = PathPlannerPath.fromChoreoTrajectory("Neutral_OneSwipe_OOTW", 0);
        PathPlannerPath overBump = PathPlannerPath.fromChoreoTrajectory("Neutral_OneSwipe_OOTW", 1);
        PathPlannerPath shooting = PathPlannerPath.fromChoreoTrajectory("Neutral_OneSwipe_OOTW", 2);

        Pose2d startingPose = toIntake.getStartingHolonomicPose().get();

        Command command = Commands.sequence(
                Commands.waitTime(delay),
                // go intake and come over bump
                Commands.deadline(
                        drivetrain.followPathCommand(toIntake),
                        intake.moveToPositionCommand(
                                () -> Intake.Constants.LINEAR.POSITION.EXTENDED).asProxy()),
                drivetrain.driveToPoseUntilAtGoalCommand(
                        () -> rotateBluePoseIfNecessary(overBump.getStartingHolonomicPose().get())),
                drivetrain.followPathCommand(overBump),
                // shoot
                drivetrain.driveToPoseUntilAtGoalCommand(
                        () -> rotateBluePoseIfNecessary(shooting.getStartingHolonomicPose().get())),
                drivetrain.followPathCommand(shooting),
                superstructure.hubScoreOnTheMoveWhileReadyCommand());

        return new AutoRoutine("One Swipe Left OOTW " + delay.in(Seconds) + "s", command,
                List.of(toIntake, overBump, shooting), startingPose);
    }

    public static AutoRoutine One_Swipe_Right_OOTW(Drivetrain drivetrain, Superstructure superstructure, Intake intake,
            ShooterHood shooterHood, Time delay) throws IOException, ParseException {
        PathPlannerPath toIntake = PathPlannerPath.fromChoreoTrajectory("Neutral_OneSwipe_OOTW", 0).mirrorPath();
        PathPlannerPath overBump = PathPlannerPath.fromChoreoTrajectory("Neutral_OneSwipe_OOTW", 1).mirrorPath();
        PathPlannerPath shooting = PathPlannerPath.fromChoreoTrajectory("Neutral_OneSwipe_OOTW", 2).mirrorPath();

        Pose2d startingPose = toIntake.getStartingHolonomicPose().get();

        Command command = Commands.sequence(
                Commands.waitTime(delay),
                // go intake and come over bump
                Commands.deadline(
                        drivetrain.followPathCommand(toIntake),
                        intake.moveToPositionCommand(
                                () -> Intake.Constants.LINEAR.POSITION.EXTENDED).asProxy()),
                drivetrain.driveToPoseUntilAtGoalCommand(
                        () -> rotateBluePoseIfNecessary(overBump.getStartingHolonomicPose().get())),
                drivetrain.followPathCommand(overBump),
                // shoot
                drivetrain.driveToPoseUntilAtGoalCommand(
                        () -> rotateBluePoseIfNecessary(shooting.getStartingHolonomicPose().get())),
                drivetrain.followPathCommand(shooting),
                superstructure.hubScoreOnTheMoveWhileReadyCommand());

        return new AutoRoutine("One Swipe Right OOTW " + delay.in(Seconds) + "s", command,
                List.of(toIntake, overBump, shooting), startingPose);
    }

    /**
     * Creates an autonomous routine that begins on the left bump, drives to the
     * depot and intakes Fuel, then backs up, shoots it, and gets near the Trench to
     * setup for the Transition period
     * 
     * @param drivetrain
     * @param superstructure
     * @param intake
     * @return the routine
     * @throws IOException    if the file cannot be read
     * @throws ParseException if the JSON cannot be parsed
     */
    public static AutoRoutine Depot(Drivetrain drivetrain, Superstructure superstructure, Intake intake)
            throws IOException, ParseException {
        PathPlannerPath toDepot = PathPlannerPath.fromChoreoTrajectory("Depot", 0);

        Pose2d startingPose = toDepot.getStartingHolonomicPose().get();

        Pose2d afterDepot = new Pose2d(Meters.of(0.4594953680038452), Meters.of(6.680494785308838),
                new Rotation2d(Degrees.of(90)));

        Command command = Commands.parallel(
                Commands.sequence(
                        Commands.deadline(
                                drivetrain.followPathCommand(toDepot),
                                intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.EXTENDED)
                                        .asProxy()),
                        drivetrain.driveToPoseUntilAtGoalCommand(() -> rotateBluePoseIfNecessary(afterDepot)),
                        Commands.waitSeconds(5.0)
                                .andThen(Commands.none())),
                Commands.waitSeconds(3.0).andThen(superstructure.hubScoreOnTheMoveWhileReadyCommand()));

        return new AutoRoutine("Depot", command, List.of(toDepot), startingPose);
    }

    /**
     * Creates an autonomous routine that begins in the right trench, picks up Fuel
     * in the neutral zone while passing it back toward the Outpost, then drives
     * back under the trench to intake dropped Fuel from the Outpost and Fuel that
     * had been passed over previously while scoring it in the hub, ending near the
     * trench to setup for the Transition period
     * 
     * @param drivetrain
     * @param superstructure
     * @param intake
     * @param shotCalculator
     * @return the routine
     * @throws IOException    if the file cannot be read
     * @throws ParseException if the JSON cannot be parsed
     */
    public static AutoRoutine Neutral_Passing_Right(Drivetrain drivetrain, Superstructure superstructure, Intake intake,
            ShotCalculator shotCalculator, ShooterHood shooterHood) throws IOException, ParseException {
        PathPlannerPath intaking1 = PathPlannerPath.fromChoreoTrajectory("Neutral_Passing", 0);
        PathPlannerPath underTrench = PathPlannerPath.fromChoreoTrajectory("Neutral_Passing", 1);
        PathPlannerPath intaking2 = PathPlannerPath.fromChoreoTrajectory("Neutral_Passing", 2);

        Pose2d startingPose = intaking1.getStartingHolonomicPose().get();

        // the pose to pass to so we don't briefly switch to the left passing pose when
        // over the midline by using adaptive
        Supplier<Pose3d> passingPoseSupplier = () -> Utils.shouldFlipValueToRed()
                ? Constants.FieldConstants.RIGHT_RED_PASSING_POSE
                : Constants.FieldConstants.RIGHT_BLUE_PASSING_POSE;

        Command command = Commands.sequence(
                // begin intaking and passing Fuel
                Commands.deadline(
                        drivetrain.followPathCommand(intaking1),
                        intake.moveToPositionCommand(
                                () -> Intake.Constants.LINEAR.POSITION.EXTENDED).asProxy(),
                        superstructure.prepareShootToArbitraryPoseCommand(
                                () -> shotCalculator.getEffectiveTargetPose(passingPoseSupplier.get(), true)),
                        superstructure.feedWhileReadyCommand()),
                // drive under trench
                drivetrain.driveToPoseUntilAtGoalCommand(
                        () -> rotateBluePoseIfNecessary(underTrench.getStartingHolonomicPose().get())),
                Commands.waitUntil(shooterHood.isStowed),
                drivetrain.followPathCommand(underTrench),
                // begin intaking previously passed Fuel and scoring in the hub
                Commands.parallel(
                        Commands.sequence(
                                drivetrain.driveToPoseUntilAtGoalCommand(
                                        () -> rotateBluePoseIfNecessary(intaking2.getStartingHolonomicPose().get())),
                                drivetrain.followPathCommand(intaking2)),
                        superstructure.hubScoreOnTheMoveWhileReadyCommand(),
                        Commands.waitSeconds(8.0).andThen(
                                intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.STOW).asProxy())));

        return new AutoRoutine("Neutral Passing Right", command, List.of(intaking1, underTrench, intaking2),
                startingPose);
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

        return new AutoRoutine("Wheel Radius", command, List.of(), Pose2d.kZero);
    }

    /**
     * Creates an autonomous routine that simply targets the hub and shoots our
     * preloaded Fuel. Can begin anywhere so long as pose is accurate.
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
        return new AutoRoutine("Shoot Preloads", command);
    }
}