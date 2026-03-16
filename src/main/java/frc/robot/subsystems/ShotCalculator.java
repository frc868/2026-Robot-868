package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Feet;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Milliseconds;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Seconds;
import static frc.robot.subsystems.ShotCalculator.Constants.*;

import java.util.function.Supplier;

import com.techhounds.houndutil.houndlib.ShootOnTheFlyCalculator;
import com.techhounds.houndutil.houndlib.Utils;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.interpolation.InterpolatingTreeMap;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

@LoggedObject
public class ShotCalculator extends SubsystemBase {
    public static final class Constants {
        public static final Time TIME_TOLERANCE = Seconds.of(0.01);
        public static final int MAX_INTERATIONS = 5;

        /**
         * The look up table for the time to reach the goal at a given distance from the
         * target
         */
        public static final InterpolatingTreeMap<Distance, Time> DISTANCE_TO_SHOT_TIME = new InterpolatingTreeMap<>(
                (a, b, query) -> Utils.inverseInterpolate(a.in(Meters), b.in(Meters), query.in(Meters)),
                (a, b, t) -> Seconds.of(Utils.interpolate(a.in(Seconds), b.in(Seconds), t)));
        static {
            // Tested
            DISTANCE_TO_SHOT_TIME.put(Feet.of(0.0), Seconds.of(0.0));
            DISTANCE_TO_SHOT_TIME.put(Feet.of(0.0), Seconds.of(0.0));
        }
    }

    private Turret turret;
    private Drivetrain drivetrain;
    private Shooter shooter;

    public ShotCalculator(Drivetrain drivetrain, Turret turret, Shooter shooter) {
        this.turret = turret;
        this.drivetrain = drivetrain;
        this.shooter = shooter;
    }

    public Pose3d getAllianceHub() {
        return Utils.shouldFlipValueToRed() ? frc.robot.Constants.FieldConstants.RED_HUB_POSE
                : frc.robot.Constants.FieldConstants.BLUE_HUB_POSE;
    }

    public Pose3d getEffectiveTargetPose(Supplier<Pose3d> targetPoseSupplier) {
        return ShootOnTheFlyCalculator
                .solveShootOnTheFly(turret.getAbsolutePose(), targetPoseSupplier.get(),
                        drivetrain.swerve.getFieldRelativeSpeeds(), drivetrain.getFieldRelativeAccelerations(),
                        shooter.goalVelocity.in(RotationsPerSecond),
                        (distance) -> DISTANCE_TO_SHOT_TIME.get(Meters.of(distance)).in(Seconds), MAX_INTERATIONS,
                        TIME_TOLERANCE.in(Seconds))
                .effectiveTargetPose();
    }

    @Log
    public Pose3d getEffectiveAllianceHubPose() {
        return getEffectiveTargetPose(() -> getAllianceHub());
    }

    @Log
    public double getTime() {
        return ShootOnTheFlyCalculator.solveShootOnTheFly(turret.getAbsolutePose(), getAllianceHub(),
                drivetrain.swerve.getFieldRelativeSpeeds(), drivetrain.getFieldRelativeAccelerations(),
                shooter.goalVelocity.in(RPM), (distance) -> DISTANCE_TO_SHOT_TIME.get(Meters.of(distance)).in(Seconds),
                MAX_INTERATIONS, TIME_TOLERANCE.in(Seconds)).flightTime();
    }

    public Distance getXYDistanceToTarget(Pose3d targetPose) {
        return Meters.of(Math.hypot(turret.getAbsolutePose().minus(targetPose).getX(),
                turret.getAbsolutePose().minus(targetPose).getY()));
    }

    // NOT shoot on the move
    @Log
    public Distance getXYDistanceToAllianceHub() {
            return getXYDistanceToTarget(getAllianceHub());
    }

    // shoot on the move
    @Log
    public Distance getEffectiveXYDistanceToAllianceHub() {
            return getXYDistanceToTarget(getEffectiveAllianceHubPose());
    }

    @Log
    public Distance getXYDistanceToNearestPassingPoint() {
        if (Utils.shouldFlipValueToRed()) {
            return getXYDistanceToTarget(frc.robot.Constants.FieldConstants.RED_HUB_POSE);
        } else {
            return getXYDistanceToTarget(frc.robot.Constants.FieldConstants.BLUE_HUB_POSE);
        }
    }
}
