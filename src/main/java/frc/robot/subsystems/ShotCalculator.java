package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;

import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

@LoggedObject
public class ShotCalculator extends SubsystemBase {
    public static final class Constants {
        public static final Pose3d RED_HUB_POSE = new Pose3d(Inches.of(469.11), Inches.of(158.84), Inches.of(72.0),
                new Rotation3d());
        public static final Pose3d BLUE_HUB_POSE = new Pose3d(Inches.of(182.11), Inches.of(158.84), Inches.of(72.0),
                new Rotation3d());
    }

    Drivetrain drivetrain = new Drivetrain();

    public ShotCalculator(Drivetrain drivetrain) {
        this.drivetrain = drivetrain;
    }

    @Log
    public double xyDistanceToShooterVelocity(double shooterToTargetDistance) {
        return 8.60953 * Math.pow(10, -7) * Math.pow(shooterToTargetDistance, 5)
                - 0.0000916079 * Math.pow(shooterToTargetDistance, 4)
                + 0.00495018 * Math.pow(shooterToTargetDistance, 3) - 0.130012 * Math.pow(shooterToTargetDistance, 2)
                + 1.608555 * shooterToTargetDistance + 3.97186;
    }

    @Log
    public double getXYDistance() {
        return Math.hypot(drivetrain.getRobotTransformToBlueHub().getMeasureX().in(Meters), drivetrain.getRobotTransformToBlueHub().getMeasureY().in(Meters));
    }

}
