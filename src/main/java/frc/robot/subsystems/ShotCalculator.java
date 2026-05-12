package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;

import com.techhounds.houndutil.houndlib.ShootOnTheFlyCalculator;
import com.techhounds.houndutil.houndlib.Utils;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.interpolation.InterpolatingTreeMap;
import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.FieldConstants;

/** A utility to calculate different places the robot should shoot to. */
@LoggedObject
public class ShotCalculator extends SubsystemBase {
    /** The unchanging variables of this utility. */
    public static final class Constants {
        /**
         * How many iterations the {@link ShootOnTheFlyCalculator} should run through.
         */
        public static final int MAX_ITERATIONS = 5;
        /** The time tolerance for the {@link ShootOnTheFlyCalculator}. */
        public static final Time TIME_TOLERANCE = Seconds.of(0.01);

        /** The look up table for the time to reach the hub at a given distance. */
        public static final InterpolatingTreeMap<Distance, Time> HUB_DISTANCE_TO_TIME_OF_FLIGHT = new InterpolatingTreeMap<>(
                (a, b, query) -> MathUtil.inverseInterpolate(a.in(Meters), b.in(Meters), query.in(Meters)),
                (a, b, t) -> Seconds.of(MathUtil.interpolate(a.in(Seconds), b.in(Seconds), t)));
        static {
            // tested
            HUB_DISTANCE_TO_TIME_OF_FLIGHT.put(Feet.of(6.2), Seconds.of(0.968));
            HUB_DISTANCE_TO_TIME_OF_FLIGHT.put(Feet.of(7.9), Seconds.of(1.134));
            HUB_DISTANCE_TO_TIME_OF_FLIGHT.put(Feet.of(9.6), Seconds.of(1.15));
            HUB_DISTANCE_TO_TIME_OF_FLIGHT.put(Feet.of(11.3), Seconds.of(1.174));
            HUB_DISTANCE_TO_TIME_OF_FLIGHT.put(Feet.of(13.1), Seconds.of(1.19));
            HUB_DISTANCE_TO_TIME_OF_FLIGHT.put(Feet.of(15.0), Seconds.of(1.226));
            HUB_DISTANCE_TO_TIME_OF_FLIGHT.put(Feet.of(17.0), Seconds.of(1.336));
            HUB_DISTANCE_TO_TIME_OF_FLIGHT.put(Feet.of(18.3), Seconds.of(1.392));
        }
        /**
         * The look up table for the time to reach a passing pose at a given distance.
         */
        public static final InterpolatingTreeMap<Distance, Time> PASSING_DISTANCE_TO_TIME_OF_FLIGHT = new InterpolatingTreeMap<>(
                (a, b, query) -> MathUtil.inverseInterpolate(a.in(Meters), b.in(Meters), query.in(Meters)),
                (a, b, t) -> Seconds.of(MathUtil.interpolate(a.in(Seconds), b.in(Seconds), t)));
        static {
            // tested
            PASSING_DISTANCE_TO_TIME_OF_FLIGHT.put(Feet.of(12.5), Seconds.of(1.16));
            PASSING_DISTANCE_TO_TIME_OF_FLIGHT.put(Feet.of(14.4), Seconds.of(1.21));
            PASSING_DISTANCE_TO_TIME_OF_FLIGHT.put(Feet.of(16.6), Seconds.of(1.28));
            PASSING_DISTANCE_TO_TIME_OF_FLIGHT.put(Feet.of(18.6), Seconds.of(1.39));
            PASSING_DISTANCE_TO_TIME_OF_FLIGHT.put(Feet.of(21.1), Seconds.of(1.47));
            PASSING_DISTANCE_TO_TIME_OF_FLIGHT.put(Feet.of(23.7), Seconds.of(1.55));
            PASSING_DISTANCE_TO_TIME_OF_FLIGHT.put(Feet.of(26.0), Seconds.of(1.64));
            PASSING_DISTANCE_TO_TIME_OF_FLIGHT.put(Feet.of(28.7), Seconds.of(1.70));
            PASSING_DISTANCE_TO_TIME_OF_FLIGHT.put(Feet.of(31.7), Seconds.of(1.80));
        }
    }

    private Turret turret;
    private Drivetrain drivetrain;
    private Shooter shooter;

    /** Initialize the shot calculator. */
    public ShotCalculator(Drivetrain drivetrain, Shooter shooter, Turret turret) {
        this.turret = turret;
        this.drivetrain = drivetrain;
        this.shooter = shooter;
    }

    /**
     * Gets whether the robot should be passing.
     * 
     * @return true if yes, false otherwise
     */
    public boolean isPassing() {
        if (Utils.isRobotRedAlliance()) {
            return turret.getAbsolutePoseInPlace().getX() < FieldConstants.RED_HUB_POSE.getX();
        } else {
            return turret.getAbsolutePoseInPlace().getX() > FieldConstants.BLUE_HUB_POSE.getX();
        }
    }

    /**
     * Get the shortest distance to any pose.
     * 
     * @param targetPose the pose to target
     * @return the distance
     */
    public Distance getXYDistanceToTarget(Pose3d targetPose) {
        return Meters
                .of(turret.getAbsolutePoseInPlace().minus(targetPose).getTranslation().toTranslation2d().getNorm());
    }

    /**
     * Get the effective position of any target considering robot velocities,
     * accelerations, and time of flight for either a passing shot or a hub shot.
     * 
     * @param targetPose the static pose to aim for
     * @param passing    whether the pose is for passing
     * @return the effective pose
     */
    public Pose3d getEffectiveTargetPose(Pose3d targetPose, boolean passing) {
        return ShootOnTheFlyCalculator.solveShootOnTheFly(
                turret.getAbsolutePoseOnTheMove(),
                targetPose,
                drivetrain.swerve.getFieldRelativeSpeeds(),
                drivetrain.getFieldRelativeAccelerations(),
                shooter.goalVelocity.in(RotationsPerSecond),
                (distance) -> {
                    if (passing) {
                        return Constants.PASSING_DISTANCE_TO_TIME_OF_FLIGHT.get(Meters.of(distance)).in(Seconds);
                    } else {
                        return Constants.HUB_DISTANCE_TO_TIME_OF_FLIGHT.get(Meters.of(distance)).in(Seconds);
                    }
                },
                Constants.MAX_ITERATIONS,
                Constants.TIME_TOLERANCE.in(Seconds))
                .effectiveTargetPose();
    }

    /**
     * Get the pose of the current alliance's hub.
     * 
     * @return the pose
     */
    @Log
    public Pose3d getAllianceHubPose() {
        return Utils.isRobotRedAlliance() ? FieldConstants.RED_HUB_POSE : FieldConstants.BLUE_HUB_POSE;
    }

    /**
     * Get the effective pose of the alliance hub considering robot velocities,
     * accelerations, and time of flight.
     * 
     * @return the effective pose
     */
    @Log
    public Pose3d getEffectiveAllianceHubPose() {
        return getEffectiveTargetPose(getAllianceHubPose(), false);
    }

    /**
     * Get the nearest passing pose on the current alliance's side.
     * 
     * @return the pose
     */
    @Log
    public Pose3d getNearestAlliancePassingPose() {
        if (Utils.isRobotRedAlliance()) {
            if (turret.getAbsolutePoseInPlace().getY() > FieldConstants.FIELD_Y_CENTER.in(Meters)) {
                return FieldConstants.RIGHT_RED_PASSING_POSE;
            } else {
                return FieldConstants.LEFT_RED_PASSING_POSE;
            }
        } else {
            if (turret.getAbsolutePoseInPlace().getY() > FieldConstants.FIELD_Y_CENTER.in(Meters)) {
                return FieldConstants.RIGHT_BLUE_PASSING_POSE;
            } else {
                return FieldConstants.LEFT_BLUE_PASSING_POSE;
            }
        }
    }

    /**
     * Get the effective pose of the nearest alliance passing pose considering robot
     * velocities, accelerations, and time of flight.
     * 
     * @return the effective pose
     */
    @Log
    public Pose3d getEffectiveNearestAlliancePassingPose() {
        return getEffectiveTargetPose(getNearestAlliancePassingPose(), true);
    }

    /**
     * Get the adaptive pose for shooting. Either nearest passing pose if in the
     * neutral zone or the alliance hub pose if on the alliance side.
     * 
     * @return the pose
     */
    @Log
    public Pose3d getAdaptiveShootingPose() {
        if (isPassing()) {
            return getNearestAlliancePassingPose();
        } else {
            return getAllianceHubPose();
        }
    }

    /**
     * Get the effective pose of the adaptive pose for shooting (either nearest
     * passing pose if in the neutral zone or the alliance hub pose if on the
     * alliance side) considering robot velocities, accelerations, and time of
     * flight.
     * 
     * @return the pose
     */
    @Log
    public Pose3d getEffectiveAdaptiveShootingPose() {
        if (isPassing()) {
            return getEffectiveNearestAlliancePassingPose();
        } else {
            return getEffectiveAllianceHubPose();
        }
    }

    // only for logging
    @Log
    public Distance getXYDistanceToAllianceHubPose() {
        return getXYDistanceToTarget(getAllianceHubPose());
    }

    // only for logging
    @Log
    public Distance getXYDistanceToNearestAlliancePassingPose() {
        return getXYDistanceToTarget(getNearestAlliancePassingPose());
    }
}
