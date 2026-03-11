package frc.robot.subsystems;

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
}