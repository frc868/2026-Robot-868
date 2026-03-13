package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Milliseconds;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Seconds;
import static frc.robot.subsystems.ShotCalculator.Constants.*;

import com.techhounds.houndutil.houndlib.ShootOnTheFlyCalculator;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

@LoggedObject
public class ShotCalculator extends SubsystemBase {
    public static final class Constants {
        public static final Time TIME_TOLERANCE = Milliseconds.of(20);
        public static final int MAX_INTERATIONS = 3;
    }

    private Turret turret;
    private Drivetrain drivetrain;
    private Shooter shooter;

    public ShotCalculator(Drivetrain drivetrain, Turret turret, Shooter shooter) {
        this.turret = turret;
        this.drivetrain = drivetrain;
        this.shooter = shooter;
    }

    @Log
    public Pose3d getEffectiveTargetPose() {
        return ShootOnTheFlyCalculator
                .solveShootOnTheFly(turret.getAbsolutePose(), frc.robot.Constants.FieldConstants.RED_HUB_POSE,
                        drivetrain.swerve.getFieldRelativeSpeeds(), drivetrain.getFieldRelativeAccelerations(),
                        shooter.goalVelocity.in(RotationsPerSecond), MAX_INTERATIONS, TIME_TOLERANCE.in(Seconds))
                .effectiveTargetPose();
    }

    public Distance getXYDistanceToTarget(Pose3d targetPose) {
        return Meters.of(Math.hypot(turret.getAbsolutePose().minus(targetPose).getX(),
                turret.getAbsolutePose().minus(targetPose).getY()));
    }

    @Log // Only for logging
    public Distance getXYDistanceToHub() {
        return getXYDistanceToTarget(frc.robot.Constants.FieldConstants.RED_HUB_POSE);
    }
}
