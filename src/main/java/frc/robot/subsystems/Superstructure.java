package frc.robot.subsystems;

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
    private final ShotCalculator shotCalculator;

    public final Trigger isReadyToShoot;

    /** Initialize the superstructure */
    public Superstructure(Drivetrain drivetrain, Feeder feeder, Intake intake, Shooter shooter, ShooterHood shooterHood,
            Spindex spindex, Turret turret, ShotCalculator shotCalculator) {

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

    public Command feedCommand() {
        return Commands.parallel(
                feeder.runRollersCommand().asProxy(),
                Commands.sequence(
                        Commands.waitSeconds(0.4),
                        spindex.runCommand().asProxy()))
                .withName("superstructure.feedCommand");
    }

    public Command prepareShootOnTheMoveCommand() {
        return Commands.parallel(
                turret.trackTargetCommand(() -> shotCalculator.getEffectiveAllianceHubPose()).asProxy(),
                shooterHood.moveToArbitraryPositionCommand(() -> ShooterHood.Constants.DISTANCE_TO_HOOD_ANGLE
                        .get(shotCalculator.getEffectiveXYDistanceToAllianceHub())).asProxy(),
                shooter.spinAtVelocityCommand(() -> Shooter.Constants.DISTANCE_TO_SHOT_SPEED
                        .get(shotCalculator.getEffectiveXYDistanceToAllianceHub())).asProxy())
                .withName("superstructure.prepareShootOnTheMove");
    }

    public Command prepareShootInPlaceCommand() {
        return Commands.parallel(
                turret.trackTargetCommand(() -> shotCalculator.getAllianceHub()),
                shooterHood.moveToArbitraryPositionCommand(() -> ShooterHood.Constants.DISTANCE_TO_HOOD_ANGLE
                        .get(shotCalculator.getXYDistanceToAllianceHub())),
                shooter.spinAtVelocityCommand(() -> Shooter.Constants.DISTANCE_TO_SHOT_SPEED
                        .get(shotCalculator.getXYDistanceToAllianceHub())))
                .withName("superstructure.prepareShootInPlace");
    }
}