package frc.robot.subsystems;

import java.util.function.Supplier;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;

/** The multi-subsystem functions of the robot */
public class Superstructure extends SubsystemBase {
    private final Drivetrain drivetrain;
    private final Feeder feeder;
    private final Intake intake;
    private final Shooter shooter;
    private final ShooterHood shooterHood;
    private final Spindex spindex;
    private final Turret turret;
    private final Climber climber;
    private final ShotCalculator shotCalculator;

    public final Trigger isReadyToShoot;

    /** Initialize the superstructure */
    public Superstructure(Climber climber, Drivetrain drivetrain, Feeder feeder, Intake intake, Shooter shooter,
            ShooterHood shooterHood, Spindex spindex, Turret turret, ShotCalculator shotCalculator) {

        this.climber = climber;
        this.drivetrain = drivetrain;
        this.feeder = feeder;
        this.intake = intake;
        this.shooter = shooter;
        this.shooterHood = shooterHood;
        this.spindex = spindex;
        this.turret = turret;
        this.shotCalculator = shotCalculator;

        isReadyToShoot = shooter.isAtGoal.and(turret.isAtGoal).and(shooterHood.isAtGoal);
    }

    /**
     * Creates a command that waits to run the spindexer until the feeder has spun
     * up
     * 
     * @return the command
     */
    public Command feedCommand() {
        return Commands.parallel(
                feeder.runRollersCommand().asProxy(),
                Commands.sequence(
                        Commands.waitSeconds(0.4),
                        spindex.runCommand().asProxy()))
                .withName("superstructure.feedCommand");
    }

    /**
     * Creates a command that has the turret, shooter hood, and shooter prepare to
     * shoot to a given pose
     * 
     * @param targetPoseSupplier a supplier of the pose to target
     * @return the command
     */
    public Command prepareShootToArbitraryPoseCommand(Supplier<Pose3d> targetPoseSupplier) {
        return Commands.parallel(
                turret.trackTargetCommand(targetPoseSupplier),
                shooterHood.moveToArbitraryPositionCommand(() -> ShooterHood.Constants.DISTANCE_TO_HOOD_ANGLE
                        .get(shotCalculator.getXYDistanceToTarget(targetPoseSupplier.get()))),
                shooter.spinAtVelocityCommand(() -> Shooter.Constants.DISTANCE_TO_SHOT_SPEED
                        .get(shotCalculator.getXYDistanceToTarget(targetPoseSupplier.get()))))
                .withName("superstructure.prepareShootToArbitraryPose");
    }

    /**
     * Creates a command that has the turret, shooter hood, and shooter prepare to
     * shoot to the alliance hub while stationary
     * 
     * @return the command
     */
    public Command prepareHubScoreInPlaceCommand() {
        return prepareShootToArbitraryPoseCommand(() -> shotCalculator.getAllianceHubPose())
                .withName("superstructure.prepareHubScoreInPlace");
    }

    /**
     * Creates a command that has the turret, shooter hood, and shooter prepare to
     * shoot to the alliance hub while moving
     * 
     * @return the command
     */
    public Command prepareHubScoreOnTheMoveCommand() {
        return prepareShootToArbitraryPoseCommand(
                () -> shotCalculator.getEffectiveTargetPose(shotCalculator.getAllianceHubPose()))
                .withName("superstructure.prepareHubScoreOnTheMove");
    }

    /**
     * Creates a command that has the turret, shooter hood, and shooter prepare to
     * shoot to either the alliance hub or the nearest passing pose depending on
     * robot pose while stationary
     * 
     * @return the command
     */
    public Command prepareAdaptiveShootInPlaceCommand() {
        return prepareShootToArbitraryPoseCommand(() -> shotCalculator.getAdaptiveShootingPose())
                .withName("superstructure.prepareAdaptiveShootInPlace");
    }

    /**
     * Creates a command that has the turret, shooter hood, and shooter prepare to
     * shoot to either the alliance hub or the nearest passing pose depending on
     * robot pose while moving
     * 
     * @return the command
     */
    public Command prepareAdaptiveShootOnTheMoveCommand() {
        return prepareShootToArbitraryPoseCommand(
                () -> shotCalculator.getEffectiveTargetPose(shotCalculator.getAdaptiveShootingPose()))
                .withName("superstructure.prepareAdaptiveShootOnTheMove");
    }
}