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
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.*;

public class Autos {

    private final static DigitalInput button = new DigitalInput(4);
    
        /**
         * Creates an autonomous routine that begins in the left trench, moves to intake
         * from center, comes back over the bump, scores while moving back to trench,
         * and then repeats.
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
                    drivetrain.driveToPoseUntilAtGoalCommand(() -> Reflector.rotateBluePoseAcrossFieldIfNecessary(
                            overBump1.getStartingHolonomicPose().get())),
                    // slowly move back to trench while scoring
                    drivetrain.followPathCommand(overBump1),
                    Commands.deadline(
                            drivetrain.followPathCommand(scoring1),
                            superstructure.hubScoreOnTheMoveWhileReadyCommand(),
                            intake.shuffleCommand()),
                    drivetrain.driveToPoseUntilAtGoalCommand(() -> Reflector.rotateBluePoseAcrossFieldIfNecessary(
                            intaking2.getStartingHolonomicPose().get())),
                    // intake before coming back over bump
                    Commands.waitUntil(shooterHood.isStowed),
                    drivetrain.followPathCommand(intaking2),
                    drivetrain.driveToPoseUntilAtGoalCommand(() -> Reflector.rotateBluePoseAcrossFieldIfNecessary(
                            overBump2.getStartingHolonomicPose().get())),
                    drivetrain.followPathCommand(overBump2),
                    // score in place
                    superstructure.hubScoreOnTheMoveWhileReadyCommand().alongWith(intake.shuffleCommand()));
    
            return new AutoRoutine("Two Swipe Left Bump", command,
                    List.of(intaking1, overBump1, scoring1, intaking2, overBump2), startingPose);
        }
    
        /**
         * Creates an autonomous routine that begins in the right trench, moves to
         * intake from center, comes back over the bump, scores while moving back to
         * trench, and then repeats.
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
            return Two_Swipe_Left_Bump(drivetrain, superstructure, intake, shooterHood, turret)
                    .mirrorRoutine("Two Swipe Right Bump");
        }
    
        /**
         * Creates an autonomous routine that begins in the left trench, moves to intake
         * from center, comes back over the bump, and scores while moving to and
         * intaking from the depot.
         * 
         * @param drivetrain
         * @param superstructure
         * @param intake
         * @return the routine
         * @throws IOException    if the file cannot be read
         * @throws ParseException if the JSON cannot be parsed
         */
        public static AutoRoutine One_Swipe_Left_Depot(Drivetrain drivetrain, Superstructure superstructure, Intake intake)
                throws IOException, ParseException {
            PathPlannerPath toIntake = PathPlannerPath.fromChoreoTrajectory("Neutral_OneSwipe_Depot", 0);
            PathPlannerPath overBump = PathPlannerPath.fromChoreoTrajectory("Neutral_OneSwipe_Depot", 1);
            PathPlannerPath toDepot = PathPlannerPath.fromChoreoTrajectory("Neutral_OneSwipe_Depot", 2);
    
            Pose2d startingPose = toIntake.getStartingHolonomicPose().get();
    
            Pose2d afterDepot = new Pose2d(Meters.of(0.46), Meters.of(6.68), new Rotation2d(Degrees.of(90)));
    
            Timer timer = new Timer();
    
            Command command = Commands.sequence(
                    Commands.runOnce(() -> {
                        timer.reset();
                        timer.start();
                    }),
                    // go intake and come over bump
                    Commands.deadline(
                            Commands.sequence(
                                    drivetrain.followPathCommand(toIntake),
                                    drivetrain.driveToPoseUntilAtGoalCommand(
                                            () -> Reflector.rotateBluePoseAcrossFieldIfNecessary(
                                                    overBump.getStartingHolonomicPose().get()))),
                            Commands.waitSeconds(0.5).andThen(intake.moveToPositionCommand(
                                    () -> Intake.Constants.LINEAR.POSITION.EXTENDED).asProxy())),
                    drivetrain.followPathCommand(overBump),
                    // go to depot and shoot
                    Commands.parallel(
                            Commands.sequence(
                                    drivetrain.driveToPoseUntilAtGoalCommand(
                                            () -> Reflector.rotateBluePoseAcrossFieldIfNecessary(
                                                    toDepot.getStartingHolonomicPose().get())),
                                    drivetrain.followPathCommand(toDepot),
                                    drivetrain.driveToPoseUntilAtGoalCommand(
                                            () -> Reflector.rotateBluePoseAcrossFieldIfNecessary(afterDepot))),
                            superstructure.hubScoreOnTheMoveWhileReadyCommand(),
                            Commands.waitUntil(() -> timer.hasElapsed(17.0)).andThen(intake.shuffleCommand().asProxy())));
    
            return new AutoRoutine("One Swipe Left Depot", command, List.of(toIntake, overBump, toDepot), startingPose);
        }
    
        /**
         * Creates an autonomous routine that begins in the left trench, moves to intake
         * from center, comes back over the bump, and scores in place before diving back
         * to the neutral zone.
         * 
         * @param drivetrain
         * @param superstructure
         * @param intake
         * @return the routine
         * @throws IOException    if the file cannot be read
         * @throws ParseException if the JSON cannot be parsed
         */
        public static AutoRoutine One_Swipe_Left(Drivetrain drivetrain, Superstructure superstructure, Intake intake)
                throws IOException, ParseException {
            PathPlannerPath toIntake = PathPlannerPath.fromChoreoTrajectory("Neutral_OneSwipe", 0);
            PathPlannerPath overBump = PathPlannerPath.fromChoreoTrajectory("Neutral_OneSwipe", 1);
            PathPlannerPath toNeutral = PathPlannerPath.fromChoreoTrajectory("Neutral_OneSwipe", 2);
    
            Pose2d startingPose = toIntake.getStartingHolonomicPose().get();
    
            Timer timer = new Timer();
    
            Command command = Commands.sequence(
                    Commands.runOnce(() -> {
                        timer.reset();
                        timer.start();
                    }),
                    // go intake and come over bump
                    Commands.deadline(
                            drivetrain.followPathCommand(toIntake),
                            Commands.waitSeconds(0.5).andThen(intake.moveToPositionCommand(
                                    () -> Intake.Constants.LINEAR.POSITION.EXTENDED).asProxy())),
                    drivetrain.driveToPoseUntilAtGoalCommand(() -> Reflector.rotateBluePoseAcrossFieldIfNecessary(
                            overBump.getStartingHolonomicPose().get())),
                    drivetrain.followPathCommand(overBump),
                    // shoot
                    Commands.parallel(
                            superstructure.hubScoreOnTheMoveWhileReadyCommand(),
                            Commands.waitSeconds(2.0).andThen(intake.shuffleCommand().asProxy()))
                            .until(() -> timer.hasElapsed(16.0)),
                    drivetrain.driveToPoseUntilAtGoalCommand(() -> Reflector.rotateBluePoseAcrossFieldIfNecessary(
                            toNeutral.getStartingHolonomicPose().get())),
                    drivetrain.followPathCommand(toNeutral));
    
            return new AutoRoutine("One Swipe Left", command, List.of(toIntake, overBump, toNeutral), startingPose);
        }
    
        /**
         * Creates an autonomous routine that begins in the right trench, moves to
         * intake from center, comes back over the bump, and scores in place before
         * diving back to the neutral zone.
         * 
         * @param drivetrain
         * @param superstructure
         * @param intake
         * @return the routine
         * @throws IOException    if the file cannot be read
         * @throws ParseException if the JSON cannot be parsed
         */
        public static AutoRoutine One_Swipe_Right(Drivetrain drivetrain, Superstructure superstructure, Intake intake)
                throws IOException, ParseException {
            return One_Swipe_Left(drivetrain, superstructure, intake).mirrorRoutine("One Swipe Right");
        }
    
        /**
         * Creates an autonomous routine that begins in the left trench, waits a given
         * time, moves to intake from center, comes back over the bump, and shoots while
         * moving to and intaking from the depot.
         * 
         * @param drivetrain
         * @param superstructure
         * @param intake
         * @param delay          how long to wait
         * @return the routine
         * @throws IOException    if the file cannot be read
         * @throws ParseException if the JSON cannot be parsed
         */
        public static AutoRoutine One_Swipe_Left_Depot_OOTW(Drivetrain drivetrain, Superstructure superstructure,
                Intake intake, Time delay) throws IOException, ParseException {
            PathPlannerPath toIntake = PathPlannerPath.fromChoreoTrajectory("Neutral_OneSwipe_Depot_OOTW", 0);
            PathPlannerPath overBump = PathPlannerPath.fromChoreoTrajectory("Neutral_OneSwipe_Depot_OOTW", 1);
            PathPlannerPath toDepot = PathPlannerPath.fromChoreoTrajectory("Neutral_OneSwipe_Depot_OOTW", 2);
    
            Pose2d startingPose = toIntake.getStartingHolonomicPose().get();
    
            Pose2d afterDepot = new Pose2d(Meters.of(0.46), Meters.of(6.68), new Rotation2d(Degrees.of(90)));
    
            Timer timer = new Timer();
    
            Command command = Commands.sequence(
                    Commands.runOnce(() -> {
                        timer.reset();
                        timer.start();
                    }),
                    Commands.waitTime(delay),
                    // go intake and come over bump
                    Commands.deadline(
                            Commands.sequence(
                                    drivetrain.followPathCommand(toIntake),
                                    drivetrain.driveToPoseUntilAtGoalCommand(
                                            () -> Reflector.rotateBluePoseAcrossFieldIfNecessary(
                                                    overBump.getStartingHolonomicPose().get()))),
                            Commands.waitSeconds(0.5).andThen(intake.moveToPositionCommand(
                                    () -> Intake.Constants.LINEAR.POSITION.EXTENDED).asProxy())),
                    drivetrain.followPathCommand(overBump),
                    // go to depot and shoot
                    Commands.parallel(
                            Commands.sequence(
                                    drivetrain.driveToPoseUntilAtGoalCommand(
                                            () -> Reflector.rotateBluePoseAcrossFieldIfNecessary(
                                                    toDepot.getStartingHolonomicPose().get())),
                                    drivetrain.followPathCommand(toDepot),
                                    drivetrain.driveToPoseUntilAtGoalCommand(
                                            () -> Reflector.rotateBluePoseAcrossFieldIfNecessary(afterDepot))),
                            superstructure.hubScoreOnTheMoveWhileReadyCommand(),
                            Commands.waitUntil(() -> timer.hasElapsed(18.5)).andThen(intake.shuffleCommand().asProxy())));
    
            return new AutoRoutine("One Swipe Left Depot OOTW " + delay.in(Seconds) + "s", command,
                    List.of(toIntake, overBump, toDepot), startingPose);
        }
    
        /**
         * Creates an autonomous routine that begins in the left trench, waits a given
         * time, moves to intake from center, comes back over the bump, parks out of the
         * way, and shoots.
         * 
         * @param drivetrain
         * @param superstructure
         * @param intake
         * @param delay          how long to wait
         * @return the routine
         * @throws IOException    if the file cannot be read
         * @throws ParseException if the JSON cannot be parsed
         */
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
                    drivetrain.driveToPoseUntilAtGoalCommand(() -> Reflector.rotateBluePoseAcrossFieldIfNecessary(
                            overBump.getStartingHolonomicPose().get())),
                    drivetrain.followPathCommand(overBump),
                    // shoot
                    drivetrain.driveToPoseUntilAtGoalCommand(() -> Reflector.rotateBluePoseAcrossFieldIfNecessary(
                            shooting.getStartingHolonomicPose().get())),
                    drivetrain.followPathCommand(shooting),
                    superstructure.hubScoreOnTheMoveWhileReadyCommand());
    
            return new AutoRoutine("One Swipe Left OOTW " + delay.in(Seconds) + "s", command,
                    List.of(toIntake, overBump, shooting), startingPose);
        }
    
        /**
         * Creates an autonomous routine that begins in the right trench, waits a given
         * time, moves to intake from center, comes back over the bump, parks out of the
         * way, and shoots.
         * 
         * @param drivetrain
         * @param superstructure
         * @param intake
         * @param delay          how long to wait
         * @return the routine
         * @throws IOException    if the file cannot be read
         * @throws ParseException if the JSON cannot be parsed
         */
        public static AutoRoutine One_Swipe_Right_OOTW(Drivetrain drivetrain, Superstructure superstructure, Intake intake,
                ShooterHood shooterHood, Time delay) throws IOException, ParseException {
            return One_Swipe_Left_OOTW(drivetrain, superstructure, intake, shooterHood, delay)
                    .mirrorRoutine("One Swipe Right OOTW " + delay.in(Seconds) + "s");
        }
    
        /**
         * Creates an autonomous routine that begins in front of the hub, drives to the
         * depot to intake, then shoots.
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
    
            Command command = Commands.sequence(
                    Commands.deadline(
                            drivetrain.followPathCommand(toDepot),
                            intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.EXTENDED)
                                    .asProxy()),
                    drivetrain.driveToPoseUntilAtGoalCommand(
                            () -> Reflector.rotateBluePoseAcrossFieldIfNecessary(afterDepot)),
                    superstructure.hubScoreOnTheMoveWhileReadyCommand());
    
            return new AutoRoutine("Depot", command, List.of(toDepot), startingPose);
        }
    
        /**
         * Creates an autonomous routine that begins in the right trench, picks up Fuel
         * in the neutral zone while passing it back toward the Outpost, then drives
         * back under the trench to intake dropped Fuel from the Outpost and Fuel that
         * had been passed over previously while scoring it in the hub, ending near the
         * trench to setup for the Transition period.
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
            Supplier<Pose3d> passingPoseSupplier = () -> Utils.isRobotRedAlliance()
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
                    drivetrain.driveToPoseUntilAtGoalCommand(() -> Reflector.rotateBluePoseAcrossFieldIfNecessary(
                            underTrench.getStartingHolonomicPose().get())),
                    Commands.waitUntil(shooterHood.isStowed),
                    drivetrain.followPathCommand(underTrench),
                    // begin intaking previously passed Fuel and scoring in the hub
                    Commands.parallel(
                            Commands.sequence(
                                    drivetrain.driveToPoseUntilAtGoalCommand(
                                            () -> Reflector.rotateBluePoseAcrossFieldIfNecessary(
                                                    intaking2.getStartingHolonomicPose().get())),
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
         * Creates an autonomous routine that backs up, targets the hub and shoots our
         * preloaded Fuel. Can begin anywhere so long as pose is accurate and intake is
         * facing driver station.
         * 
         * @param drivetrain
         * @param superstructure
         * @return the routine
         */
        public static AutoRoutine Shoot_Preloads(Drivetrain drivetrain, Superstructure superstructure) {
            Command command = Commands.sequence(
                    drivetrain.teleopDriveCommand(() -> 0.25, () -> 0.0, () -> 0.0).withTimeout(1.5),
                    superstructure.prepareHubScoreOnTheMoveCommand());
            return new AutoRoutine("Shoot Preloads", command);
        }
    
        public static AutoRoutine Demo(Superstructure superstructure, Turret turret, ShooterHood shooterHood,
                Shooter shooter) {
    
            Command command = Commands.repeatingSequence(
                    Commands.repeatingSequence(
                            turret.moveToPositionCommand(() -> Turret.Constants.POSITION.MIN).asProxy(),
                            Commands.waitSeconds(5.0),
                            turret.moveToPositionCommand(() -> Turret.Constants.POSITION.MAX).asProxy(),
                            Commands.waitSeconds(5.0)).until(() -> !button.get()));
                // Commands.waitSeconds(5.0),
                // Commands.deadline(
                //         Commands.waitSeconds(10.0),
                //         shooterHood.moveToArbitraryPositionCommand(() -> Degrees.of(20.0)).asProxy().andThen(
                //                 shooterHood.moveToCurrentGoalCommand().asProxy()),
                //         turret.moveToArbitraryPositionCommand(() -> Degrees.of(180.0)).asProxy(),
                //         shooter.spinAtVelocityCommand(() -> RPM.of(2000.0)).asProxy(),
                //         Commands.waitSeconds(3.0).andThen(superstructure.feedCommand())),
                // superstructure.feedReverseCommand().withTimeout(0.5));

        return new AutoRoutine("Demo Mode", command);
    }
}