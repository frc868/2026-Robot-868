package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Feet;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Seconds;

import com.techhounds.houndutil.houndlib.ShootOnTheFlyCalculator;
import com.techhounds.houndutil.houndlib.Utils;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.interpolation.InterpolatingTreeMap;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.FieldConstants;

@LoggedObject
public class ShotCalculator extends SubsystemBase {
    public static final class Constants {
        public static final Time TIME_TOLERANCE = Seconds.of(0.01);
        public static final int MAX_INTERATIONS = 5;

        /**
         * The look up table for the time to reach the goal at a given distance from the
         * target
         */
        public static final InterpolatingTreeMap<Distance, Time> DISTANCE_TO_TIME_OF_FLIGHT = new InterpolatingTreeMap<>(
                (a, b, query) -> Utils.inverseInterpolate(a.in(Meters), b.in(Meters), query.in(Meters)),
                (a, b, t) -> Seconds.of(Utils.interpolate(a.in(Seconds), b.in(Seconds), t)));
        static {
            // lifted from 6328 Mechanical Advantage
            DISTANCE_TO_TIME_OF_FLIGHT.put(Meters.of(5.68), Seconds.of(1.16));
            DISTANCE_TO_TIME_OF_FLIGHT.put(Meters.of(4.55), Seconds.of(1.12));
            DISTANCE_TO_TIME_OF_FLIGHT.put(Meters.of(3.15), Seconds.of(1.11));
            DISTANCE_TO_TIME_OF_FLIGHT.put(Meters.of(1.88), Seconds.of(1.09));
            DISTANCE_TO_TIME_OF_FLIGHT.put(Meters.of(1.38), Seconds.of(0.90));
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

    /**
     * Get the effective pose of a given target pose, considering robot velocities,
     * accelerations, and time of flight
     * 
     * @param targetPose a supplier of the pose to target
     * @return
     */
    public Pose3d getEffectiveTargetPose(Pose3d targetPose) {
        return ShootOnTheFlyCalculator
                .solveShootOnTheFly(turret.getAbsolutePose(), targetPose,
                        drivetrain.swerve.getFieldRelativeSpeeds(), drivetrain.getFieldRelativeAccelerations(),
                        shooter.goalVelocity.in(RotationsPerSecond),
                        (distance) -> Constants.DISTANCE_TO_TIME_OF_FLIGHT.get(Meters.of(distance)).in(Seconds),
                        Constants.MAX_INTERATIONS,
                        Constants.TIME_TOLERANCE.in(Seconds))
                .effectiveTargetPose();
    }
    
    // only for logging
    @Log
    public Pose3d getEffectiveAllianceHubPose() {
        return getEffectiveTargetPose(getAllianceHubPose());
    }

    /**
     * Get the shortest distance to any pose
     * 
     * @param targetPose the pose to target
     * @return the distance
     */
    public Distance getXYDistanceToTarget(Pose3d targetPose) {
        return Meters.of(Math.hypot(turret.getAbsolutePose().minus(targetPose).getX(),
                turret.getAbsolutePose().minus(targetPose).getY()));
    }

    /**
     * Get the pose of the current alliance's hub
     * 
     * @return the pose
     */
    @Log
    public Pose3d getAllianceHubPose() {
        return Utils.shouldFlipValueToRed() ? FieldConstants.RED_HUB_POSE : FieldConstants.BLUE_HUB_POSE;
    }

    // only for logging
    @Log
    public Distance getXYDistanceToAllianceHubPose() {
        return getXYDistanceToTarget(getAllianceHubPose());
    }

    /**
     * Get the nearest passing pose on the current alliance's side
     * 
     * @return the pose
     */
    @Log
    public Pose3d getNearestAlliancePassingPose() {
        if (Utils.shouldFlipValueToRed()) {
            if (drivetrain.swerve.getPose().getY() > FieldConstants.FIELD_Y_CENTER.in(Meters)) {
                return FieldConstants.RIGHT_RED_PASSING_POSE;
            } else {
                return FieldConstants.LEFT_RED_PASSING_POSE;
            }
        } else {
            if (drivetrain.swerve.getPose().getY() > FieldConstants.FIELD_Y_CENTER.in(Meters)) {
                return FieldConstants.RIGHT_BLUE_PASSING_POSE;
            } else {
                return FieldConstants.LEFT_BLUE_PASSING_POSE;
            }
        }
    }

    /**
     * Get the adaptive pose for shooting. Either nearest passing pose if in the
     * neutral zone or the alliance hub pose if on the alliance side
     * 
     * @return the pose
     */
    @Log
    public Pose3d getAdaptiveShootingPose() {
        if (drivetrain.swerve.getPose().getX() > FieldConstants.BLUE_HUB_POSE.getX()
                && drivetrain.swerve.getPose().getX() < FieldConstants.RED_HUB_POSE.getX()) {
            return getNearestAlliancePassingPose();
        } else {
            return getAllianceHubPose();
        }
    }
}
