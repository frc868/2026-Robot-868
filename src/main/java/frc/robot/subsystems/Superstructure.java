package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Degrees;

import java.util.function.Supplier;

import com.techhounds.houndutil.houndlib.commands.ContinuousConditionalCommand;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;

/** The multi-subsystem functions of the robot. */
@LoggedObject
public class Superstructure extends SubsystemBase {
    private final Drivetrain drivetrain;
    private final Feeder feeder;
    private final Intake intake;
    private final Shooter shooter;
    private final ShooterHood shooterHood;
    private final Hopper hopper;
    private final Turret turret;
    private final ShotCalculator shotCalculator;

    /** Whether the robot is currently aimed and ready to shoot. */
    @Log
    public final Trigger isReadyToShoot;
    /** Whether all subsystems have been initialized. */
    @Log
    public final Trigger isInitialized;
    /** Whether the robot should pass or hub score. */
    @Log
    public final Trigger isPassing;

    // TODO global states file for above and overrides + disable sotm + disable LUTs
    // in case pose
    // fails to allow set pose shooting

    /** Initialize the superstructure. */
    public Superstructure(Drivetrain drivetrain, Feeder feeder, Intake intake, Shooter shooter,
            ShooterHood shooterHood, Hopper hopper, Turret turret, ShotCalculator shotCalculator) {

        this.drivetrain = drivetrain;
        this.feeder = feeder;
        this.intake = intake;
        this.shooter = shooter;
        this.shooterHood = shooterHood;
        this.hopper = hopper;
        this.turret = turret;
        this.shotCalculator = shotCalculator;

        // debounce rising edge only so we can immediately shoot but avoid flickering
        isReadyToShoot = turret.isAtGoal.debounce(0.05, DebounceType.kFalling);
        isInitialized = new Trigger(() -> drivetrain.getInitialized() && turret.getInitialized()
                && intake.getInitialized() && shooterHood.getInitialized());
        isPassing = new Trigger(() -> shotCalculator.isPassing());
    }

    // @Override
    // public void simulationPeriodic() {
    // DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    // }

    /**
     * Creates a command that waits to run the hopper until the feeder has spun
     * up.
     * 
     * @return the command
     */
    public Command feedCommand() {
        return Commands.parallel(
                feeder.runRollersCommand(),
                Commands.waitSeconds(0.1).andThen(hopper.runRollersCommand()))
                .withName("superstructure.feedCommand");
    }

    /**
     * Creates a command that feeds into the shooter only while the robot is ready
     * to shoot, stopping and resuming as necessary.
     * 
     * @return the command
     */
    public Command feedWhileReadyCommand() {
        return new ContinuousConditionalCommand(
                feedCommand(),
                Commands.idle(),
                isReadyToShoot).withName("superstructure.feedWhileReady");
    }

    /**
     * Creates a command that runs the indexing systems in reverse to eject Fuel out
     * the intake.
     * 
     * @return the command
     */
    public Command feedReverseCommand() {
        return Commands.parallel(
                intake.reverseRollersCommand().asProxy(),
                hopper.reverseRollersCommand().asProxy())
                .withName("superstructure.feedReverse");
    }

    /**
     * Creates a command that has the turret, shooter hood, and shooter prepare to
     * shoot to a given pose. Uses different LUTs depending on passing status.
     * 
     * @param targetPoseSupplier a supplier of the pose to target
     * @return the command
     */
    public Command prepareShootToArbitraryPoseCommand(Supplier<Pose3d> targetPoseSupplier) {
        return Commands.parallel(
                turret.trackTargetOnTheMoveCommand(targetPoseSupplier).asProxy(),
                Commands.either(
                        Commands.parallel(
                                shooterHood.targetPassingCommand(
                                        () -> shotCalculator.getXYDistanceToTarget(targetPoseSupplier.get())).asProxy(),
                                shooter.targetPassingCommand(
                                        () -> shotCalculator.getXYDistanceToTarget(targetPoseSupplier.get()))
                                        .asProxy()),
                        Commands.parallel(
                                shooterHood.targetHubCommand(
                                        () -> shotCalculator.getXYDistanceToTarget(targetPoseSupplier.get())).asProxy(),
                                shooter.targetHubCommand(
                                        () -> shotCalculator.getXYDistanceToTarget(targetPoseSupplier.get()))
                                        .asProxy()),
                        isPassing))
                .withName("superstructure.prepareShootToArbitraryPose");
    }

    /**
     * Creates a command that has the turret, shooter hood, and shooter prepare to
     * shoot to the alliance hub while stationary.
     * 
     * @return the command
     */
    public Command prepareHubScoreInPlaceCommand() {
        return prepareShootToArbitraryPoseCommand(() -> shotCalculator.getAllianceHubPose())
                .withName("superstructure.prepareHubScoreInPlace");
    }

    /**
     * Creates a command that has the turret, shooter hood, and shooter prepare to
     * shoot to the alliance hub while moving.
     * 
     * @return the command
     */
    public Command prepareHubScoreOnTheMoveCommand() {
        return prepareShootToArbitraryPoseCommand(() -> shotCalculator.getEffectiveAllianceHubPose())
                .withName("superstructure.prepareHubScoreOnTheMove");
    }

    /**
     * Creates a command that has the turret, shooter hood, and shooter prepare to
     * shoot to the nearest alliance passing pose while stationary.
     * 
     * @return the command
     */
    public Command preparePassingInPlaceCommand() {
        return prepareShootToArbitraryPoseCommand(() -> shotCalculator.getNearestAlliancePassingPose())
                .withName("superstructure.preparePassingInPlace");
    }

    /**
     * Creates a command that has the turret, shooter hood, and shooter prepare to
     * shoot to the nearest alliance passing pose while moving.
     * 
     * @return the command
     */
    public Command preparePassingOnTheMoveCommand() {
        return prepareShootToArbitraryPoseCommand(() -> shotCalculator.getEffectiveNearestAlliancePassingPose())
                .withName("superstructure.preparePassingOnTheMove");
    }

    /**
     * Creates a command that has the turret, shooter hood, and shooter prepare to
     * shoot to either the alliance hub or the nearest passing pose depending on
     * robot pose while stationary.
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
     * robot pose while moving.
     * 
     * @return the command
     */
    public Command prepareAdaptiveShootOnTheMoveCommand() {
        return prepareShootToArbitraryPoseCommand(() -> shotCalculator.getEffectiveAdaptiveShootingPose())
                .withName("superstructure.prepareAdaptiveShootOnTheMove");
    }

    /**
     * Creates a command that has the robot score in the hub only while ready to
     * shoot, stopping and resuming as necessary while moving.
     * 
     * @return the command
     */
    public Command hubScoreOnTheMoveWhileReadyCommand() {
        return Commands.parallel(
                prepareHubScoreOnTheMoveCommand(),
                feedWhileReadyCommand()).withName("superstructure.hubScoreOnTheMoveWhileReady");
    }

    /**
     * Creates a command that moves everything to zero. Useful before powering off.
     * 
     * @return the command
     */
    public Command moveAllToZeroCommand() {
        return Commands.parallel(
                intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.ZERO),
                shooterHood.moveToPositionCommand(() -> ShooterHood.Constants.POSITION.ZERO),
                turret.moveToPositionCommand(() -> Turret.Constants.POSITION.ZERO),
                drivetrain.controlledRotateCommand(() -> Degrees.zero())).withName("superstructure.moveAllToZero");
    }
}