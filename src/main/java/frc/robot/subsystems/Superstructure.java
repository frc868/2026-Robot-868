package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Degrees;

import java.util.Optional;
import java.util.function.Supplier;

import com.techhounds.houndutil.houndlib.Utils;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants;

/** The multi-subsystem functions of the robot */
@LoggedObject
public class Superstructure extends SubsystemBase {
    private final Drivetrain drivetrain;
    private final Feeder feeder;
    private final Intake intake;
    private final Shooter shooter;
    private final ShooterHood shooterHood;
    private final Hopper hopper;
    private final Turret turret;
    private final Climber climber;
    private final ShotCalculator shotCalculator;

    @Log
    public final Trigger isReadyToShoot;
    @Log
    public final Trigger isAllianceHubActive;
    @Log
    public final Trigger isInitialized;
    @Log
    public final Trigger isPassing;

    /** Initialize the superstructure */
    public Superstructure(Climber climber, Drivetrain drivetrain, Feeder feeder, Intake intake, Shooter shooter,
            ShooterHood shooterHood, Hopper hopper, Turret turret, ShotCalculator shotCalculator) {

        this.climber = climber;
        this.drivetrain = drivetrain;
        this.feeder = feeder;
        this.intake = intake;
        this.shooter = shooter;
        this.shooterHood = shooterHood;
        this.hopper = hopper;
        this.turret = turret;
        this.shotCalculator = shotCalculator;

        isReadyToShoot = turret.isAtGoal; // TODO change once shooter control is better
        // lifted directly from WPILib 2026 docs
        isAllianceHubActive = new Trigger(() -> {
            Optional<Alliance> alliance = DriverStation.getAlliance();
            // If we have no alliance, we cannot be enabled, therefore no hub.
            if (alliance.isEmpty()) {
                return false;
            }
            // Hub is always enabled in autonomous.
            if (DriverStation.isAutonomousEnabled()) {
                return true;
            }
            // At this point, if we're not teleop enabled, there is no hub.
            if (!DriverStation.isTeleopEnabled()) {
                return false;
            }

            // We're teleop enabled, compute.
            double matchTime = DriverStation.getMatchTime();
            String gameData = DriverStation.getGameSpecificMessage();
            // If we have no game data, we cannot compute, assume hub is active, as its
            // likely early in teleop.
            if (gameData.isEmpty()) {
                return true;
            }
            boolean redInactiveFirst = false;
            switch (gameData.charAt(0)) {
                case 'R' -> redInactiveFirst = true;
                case 'B' -> redInactiveFirst = false;
                default -> {
                    // If we have invalid game data, assume hub is active.
                    return true;
                }
            }

            // Shift was is active for blue if red won auto, or red if blue won auto.
            boolean shift1Active = switch (alliance.get()) {
                case Red -> !redInactiveFirst;
                case Blue -> redInactiveFirst;
            };

            if (matchTime > 130) {
                // Transition shift, hub is active.
                return true;
            } else if (matchTime > 105) {
                // Shift 1
                return shift1Active;
            } else if (matchTime > 80) {
                // Shift 2
                return !shift1Active;
            } else if (matchTime > 55) {
                // Shift 3
                return shift1Active;
            } else if (matchTime > 30) {
                // Shift 4
                return !shift1Active;
            } else {
                // End game, hub always active.
                return true;
            }
        });
        isInitialized = new Trigger(() -> drivetrain.swerve.getInitialized() && turret.getInitialized()
                && intake.getInitialized() && shooterHood.getInitialized());
        isPassing = new Trigger(() -> {
            if (Utils.shouldFlipValueToRed()) {
                return shotCalculator.getAdaptiveShootingPose().getX() > Constants.FieldConstants.RED_HUB_POSE.getX();
            } else {
                return shotCalculator.getAdaptiveShootingPose().getX() < Constants.FieldConstants.BLUE_HUB_POSE.getX();
            }
        });
    }

    @Override
    public void simulationPeriodic() {
        DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    }

    /**
     * Creates a command that waits to run the hopper until the feeder has spun
     * up
     * 
     * @return the command
     */
    public Command feedCommand() {
        return Commands.parallel(
                feeder.runRollersCommand(),
                Commands.sequence(
                        Commands.waitSeconds(0.2),
                        hopper.runRollersCommand()))
                .withName("superstructure.feedCommand");
    }

    public Command feedReverseCommand() {
        return Commands.parallel(
                intake.reverseRollersCommand(),
                hopper.reverseRollersCommand()).finallyDo(() -> intake.runRollersCommand().schedule())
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
                turret.trackTargetOnTheMoveCommand(targetPoseSupplier),
                Commands.either(
                        Commands.parallel(
                                shooterHood.targetPassingCommand(
                                        () -> shotCalculator.getXYDistanceToTarget(targetPoseSupplier.get())),
                                shooter.targetPassingCommand(
                                        () -> shotCalculator.getXYDistanceToTarget(targetPoseSupplier.get()))),
                        Commands.parallel(
                                shooterHood.targetHubCommand(
                                        () -> shotCalculator.getXYDistanceToTarget(targetPoseSupplier.get())),
                                shooter.targetHubCommand(
                                        () -> shotCalculator.getXYDistanceToTarget(targetPoseSupplier.get()))),
                        isPassing))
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
     * shoot to the nearest alliance passing pose while stationary
     * 
     * @return the command
     */
    public Command preparePassingInPlaceCommand() {
        return prepareShootToArbitraryPoseCommand(() -> shotCalculator.getNearestAlliancePassingPose())
                .withName("superstructure.preparePassingInPlace");
    }

    /**
     * Creates a command that has the turret, shooter hood, and shooter prepare to
     * shoot to the nearest alliance passing pose while moving
     * 
     * @return the command
     */
    public Command preparePassingOnTheMoveCommand() {
        return prepareShootToArbitraryPoseCommand(
                () -> shotCalculator.getEffectiveTargetPose(shotCalculator.getNearestAlliancePassingPose()))
                .withName("superstructure.preparePassingOnTheMove");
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

    /**
     * Creates a command that moves everything to zero. Useful before powering off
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