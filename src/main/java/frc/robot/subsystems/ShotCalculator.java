package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;

import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

@LoggedObject
public class ShotCalculator extends SubsystemBase {
    public static final class Constants {
        public static final Pose3d RED_HUB_POSE = new Pose3d(Inches.of(469.11), Inches.of(158.84), Inches.of(72.0),
                new Rotation3d());
        public static final Pose3d BLUE_HUB_POSE = new Pose3d(Inches.of(182.11), Inches.of(158.84), Inches.of(72.0),
                new Rotation3d());
    }

    Turret turret;
    Drivetrain drivetrain;

    public ShotCalculator(Drivetrain drivetrain, Turret turret) {
        this.turret = turret;
        this.drivetrain = drivetrain;
    }

    @Log
    public double xyDistanceToShooterVelocity(double shooterToTargetDistance) {
        return 0.00000221 * Math.pow(shooterToTargetDistance, 5)
                - 0.000211973 * Math.pow(shooterToTargetDistance, 4)
                + 0.00875276 * Math.pow(shooterToTargetDistance, 3)
                - 0.177386 * Math.pow(shooterToTargetDistance, 2)
                + 1.74948 * shooterToTargetDistance
                + 3.91841;
    }

    @Log
    public double getXYDistance() {
        return Math.hypot(turret.getAbsolutePose().getX(), turret.getAbsolutePose().getY());
    }

    public Angle getTargetHoodAngle(LinearVelocity shooterVelocity, Distance distanceToGoal) {
        return Degrees.of(90 - (Math.atan((Math.pow(shooterVelocity.in(MetersPerSecond), 2.0) + Math.sqrt(Math.pow(shooterVelocity.in(MetersPerSecond), 4) - 9.81 * (9.81 * Math.pow(distanceToGoal.in(Meters), 2) + 2 * 1.3536613 * Math.pow(shooterVelocity.in(MetersPerSecond), 2)))) / (9.81 * distanceToGoal.in(Meters))) * (180 / Math.PI)));
    }
}
