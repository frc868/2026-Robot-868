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

        isReadyToShoot = shooter.isAtGoal.and(turret.isAtGoal);
    }

    public Command prepareShootOnTheMoveCommand() {
        return Commands.parallel(
                turret.trackTargetCommand(() -> shotCalculator.getEffectiveTargetPose()),
                shooterHood.moveToArbitraryPositionCommand(() -> ShooterHood.Constants.DISTANCE_TO_HOOD_ANGLE
                        .get(shotCalculator.getXYDistanceToTarget(shotCalculator.getEffectiveTargetPose()))),
                shooter.spinAtVelocityCommand(() -> Shooter.Constants.DISTANCE_TO_SHOT_SPEED
                        .get(shotCalculator.getXYDistanceToTarget(shotCalculator.getEffectiveTargetPose()))));
    }

    public Command feedCommand() {
        return Commands.sequence(
            feeder.runRollersCommand(),
            Commands.waitSeconds(.5),
            spindex.setOverridenSpeedCommand(() -> 1.0));
    }
}