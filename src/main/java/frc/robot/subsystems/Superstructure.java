package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Seconds;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/** The multi-subsystem functions of the robot */
public class Superstructure extends SubsystemBase {
    private final Drivetrain drivetrain;
    private final Feeder feeder;
    private final Intake intake;
    private final Shooter shooter;
    private final ShooterHood shooterHood;
    private final Spindex spindex;
    private final Turret turret;

    /** Initialize the superstructure */
    public Superstructure(Drivetrain drivetrain, Feeder feeder, Intake intake, Shooter shooter, ShooterHood shooterHood,
            Spindex spindex, Turret turret) {

        this.drivetrain = drivetrain;
        this.feeder = feeder;
        this.intake = intake;
        this.shooter = shooter;
        this.shooterHood = shooterHood;
        this.spindex = spindex;
        this.turret = turret;
    }

    /**
     * Creates a command that toggles the state of the intake between extended and
     * stow
     * 
     * @return the command
     */
    public Command toggleIntakeExtensionCommand() {
        return Commands.either(
                intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.EXTENDED).asProxy(),
                intake.moveToPositionCommand(() -> Intake.Constants.LINEAR.POSITION.STOW).asProxy(),
                intake.isStowed).withName("superstrucure.toggleIntakeExtension");
    }

    /**
     * Creates a command that runs the spindexer backward a half rotation before
     * running forward to prevent fuel from getting stuck
     * 
     * @return the command
     */
    public Command runSpindexCommand() {
        return Commands.sequence(
                spindex.setOverridenSpeedCommand(() -> .5).withTimeout(.5).asProxy(),
                spindex.setOverridenSpeedCommand(() -> 1.0).asProxy())
                // spindex.spinAtVelocityCommand(() ->
                // RotationsPerSecond.of(1.0)).withTimeout(.5).asProxy(),
                // spindex.spinAtVelocityCommand(() -> RotationsPerSecond.of(2.0)).asProxy())
                .withName("superstructure.runSpindexCommand");
    }

    /**
     * Creates a command that slowly stows the intake
     * 
     * @return the command
     */
    public Command stowIntakeSlowCommand() {
        return Commands
                .repeatingSequence(
                        intake.movePositionDeltaCommand(() -> Inches.of(2)).raceWith(Commands.waitSeconds(1)))
                .until(intake.isStowed).withName("superstructure.stowIntakeCommand");
    }
}