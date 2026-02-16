package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.Vision.Constants.*;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;

import org.photonvision.EstimatedRobotPose;
import org.photonvision.simulation.VisionSystemSim;

import com.techhounds.houndutil.houndlib.AprilTagPhotonCamera;
import com.techhounds.houndutil.houndlib.AprilTagPhotonCamera.PhotonCameraConstants;
import com.techhounds.houndutil.houndlib.TriConsumer;
import com.techhounds.houndutil.houndlib.subsystems.BaseVision;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.Pair;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/** The robot's vision subsystem for x, y positioning */
@LoggedObject
public class Vision extends SubsystemBase implements BaseVision {
    public static final class Constants {
        /**
         * The transformations from the center of the robot to each camera's lens center
         */
        public static final Transform3d[] ROBOT_TO_CAMS = new Transform3d[] {
                // Back left corner back-facing camera
                new Transform3d(
                        new Translation3d(
                                Inches.of(-13.5), // TODO
                                Inches.of(-13.5), // TODO
                                Inches.of(22.0)), // TODO
                        new Rotation3d(
                                Degrees.of(0.0), // TODO
                                Degrees.of(10.0), // TODO
                                Degrees.of(170.0))), // TODO
                // Back left corner left-facing camera
                new Transform3d(
                        new Translation3d(
                                Inches.of(-13.5), // TODO
                                Inches.of(-13.5), // TODO
                                Inches.of(22.0)), // TODO
                        new Rotation3d(
                                Degrees.of(0.0), // TODO
                                Degrees.of(10.0), // TODO
                                Degrees.of(-45.0))), // TODO
                // Back right corner back-facing camera
                new Transform3d(
                        new Translation3d(
                                Inches.of(13.5), // TODO
                                Inches.of(-13.5), // TODO
                                Inches.of(22.0)), // TODO
                        new Rotation3d(
                                Degrees.of(0.0), // TODO
                                Degrees.of(10.0), // TODO
                                Degrees.of(190.0))), // TODO
                // Back right corner right-facing camera
                new Transform3d(
                        new Translation3d(
                                Inches.of(13.5), // TODO
                                Inches.of(-13.5), // TODO
                                Inches.of(22.0)), // TODO
                        new Rotation3d(
                                Degrees.of(0.0), // TODO
                                Degrees.of(10.0), // TODO
                                Degrees.of(45.0))) // TODO
        };

        /** The constants for all cameras */
        public static final PhotonCameraConstants CAMERA_CONSTANTS = new PhotonCameraConstants();
        static {
            CAMERA_CONSTANTS.WIDTH = 1600;
            CAMERA_CONSTANTS.HEIGHT = 1304;
            CAMERA_CONSTANTS.FOV = 55.0; // TODO
            CAMERA_CONSTANTS.FPS = 60.0; // TODO
            CAMERA_CONSTANTS.AVG_LATENCY = 30;
            CAMERA_CONSTANTS.STDDEV_LATENCY = 15;
        }

        /**
         * The standard deviations (x, y, theta) for vision measurements with multiple
         * AprilTags
         */
        public static final Matrix<N3, N1> SINGLE_TAG_STD_DEVS = VecBuilder.fill(0.5, 0.5, Double.MAX_VALUE);
        /**
         * The standard deviations (x, y, theta) for vision measurements with only one
         * AprilTag
         */
        public static final Matrix<N3, N1> MULTI_TAG_STD_DEVS = VecBuilder.fill(0.1, 0.1, Double.MAX_VALUE);
        /**
         * The standard deviations (x, y, theta) for vision measurements with multiple
         * AprilTags during teleop
         */
        public static final Matrix<N3, N1> MULTI_TAG_TELEOP_STD_DEVS = VecBuilder.fill(0.01, 0.01, Double.MAX_VALUE);
        /**
         * The standard deviations (x, y, theta) for trig vision measurements with only
         * one AprilTag
         */
        public static final Matrix<N3, N1> SINGLE_TAG_PRECISE_STD_DEVS = VecBuilder.fill(0.05, 0.05, Double.MAX_VALUE);

        /** The layout of the AprilTags on the field */
        public static final AprilTagFieldLayout field = AprilTagFieldLayout
                .loadField(AprilTagFields.k2026RebuiltWelded);
    }

    /**
     * The consumer for vision measurements, taking in the pose, the timestamp, and
     * the standard deviations
     */
    private TriConsumer<Pose2d, Double, Matrix<N3, N1>> visionMeasurementConsumer = null;

    /**
     * The consumer for trig vision measurements, taking in the pose, the timestamp,
     * and the standard deviations
     */
    private TriConsumer<Pose2d, Double, Matrix<N3, N1>> preciseVisionMeasurementConsumer = null;

    /**
     * The pose estimator to receive the latest robot position from (used for
     * logging and the "closest to last pose" strategy).
     */
    private SwerveDrivePoseEstimator poseEstimator = null;

    /**
     * Pose supplier for a ground source of truth pose via odometry, for simulation
     */
    private Supplier<Pose2d> simPoseSupplier = null;

    /** Supplier for drivetrain heading, used to provide rotation information */
    private Supplier<Rotation2d> headingSupplier = null;

    /**
     * Supplier for drivetrain chassis speeds, used to disable pose estimation when
     * moving too quickly
     */
    private Supplier<ChassisSpeeds> chassisSpeedsSupplier = null;

    /** A simulation of this vision subsystem */
    private final VisionSystemSim sim = new VisionSystemSim("main");

    /** A ThriftyCam on the back left of the robot, facing backwards */
    private final AprilTagPhotonCamera camBackLeftBack = new AprilTagPhotonCamera("backLeftBack", ROBOT_TO_CAMS[0],
            CAMERA_CONSTANTS, 0.2, 0.1, field); // TODO

    /** A ThriftyCam on the back left of the robot, facing left */
    private final AprilTagPhotonCamera camBackLeftLeft = new AprilTagPhotonCamera("backLeftLeft", ROBOT_TO_CAMS[1],
            CAMERA_CONSTANTS, 0.2, 0.1, field); // TODO

    /** A ThriftyCam on the back right of the robot, facing backwards */
    private final AprilTagPhotonCamera camBackRightBack = new AprilTagPhotonCamera("backRightBack", ROBOT_TO_CAMS[2],
            CAMERA_CONSTANTS, 0.2, 0.1, field); // TODO

    /** A ThriftyCam on the back right of the robot, facing right */
    private final AprilTagPhotonCamera camBackRightRight = new AprilTagPhotonCamera("backRightRight", ROBOT_TO_CAMS[3],
            CAMERA_CONSTANTS, 0.2, 0.1, field); // TODO

    /** An array of all the cameras */
    private final AprilTagPhotonCamera[] cameras = new AprilTagPhotonCamera[] {
            camBackLeftBack, camBackLeftLeft, camBackRightBack, camBackRightRight
    };

    /** The latest poses */
    private final Pose3d[] latestUsedPoses = new Pose3d[cameras.length];
    /** The latest trig poses */
    private final Pose3d[] latestUsedTrigPoses = new Pose3d[cameras.length];

    /** Intialize vision */
    public Vision() {
        for (int i = 0; i < cameras.length; i++) {
            latestUsedPoses[i] = Pose3d.kZero;
            latestUsedTrigPoses[i] = Pose3d.kZero;
        }

        if (RobotBase.isSimulation()) {
            sim.addAprilTags(field);
            for (AprilTagPhotonCamera camera : cameras) {
                sim.addCamera(camera.getSim(), camera.getRobotToCam());
            }
        }
    }

    /** Periodically update vision estimates */
    @Override
    public void periodic() {
        updateVisionEstimates();
    }

    /** Periodically update the sim */
    @Override
    public void simulationPeriodic() {
        sim.update(simPoseSupplier.get());
    }

    @Override
    public void updateVisionEstimates() {
        if (poseEstimator == null) {
            return;
        }

        Pose2d prevEstimatedRobotPose = poseEstimator.getEstimatedPosition();
        for (int i = 0; i < cameras.length; i++) {
            AprilTagPhotonCamera photonCamera = cameras[i];

            // HEADING
            photonCamera.addHeadingData(Timer.getFPGATimestamp(), headingSupplier.get());
            photonCamera.update(prevEstimatedRobotPose, SINGLE_TAG_STD_DEVS,
                    DriverStation.isAutonomous() ? MULTI_TAG_STD_DEVS : MULTI_TAG_TELEOP_STD_DEVS);

            List<Pair<EstimatedRobotPose, Matrix<N3, N1>>> robotPoses = photonCamera.getEstimatedRobotPoses();
            List<EstimatedRobotPose> trigPoses = photonCamera.getEstimatedTrigPoses();

            latestUsedPoses[i] = new Pose3d(-100, -100, -100, new Rotation3d());
            latestUsedTrigPoses[i] = new Pose3d(-100, -100, -100, new Rotation3d());

            for (Pair<EstimatedRobotPose, Matrix<N3, N1>> item : robotPoses) {
                EstimatedRobotPose estPose = item.getFirst();
                Matrix<N3, N1> stddevs = item.getSecond();

                latestUsedPoses[i] = estPose.estimatedPose;
                Pose2d pose = estPose.estimatedPose.toPose2d();

                double normSpeed = new Translation2d(chassisSpeedsSupplier.get().vxMetersPerSecond,
                        chassisSpeedsSupplier.get().vyMetersPerSecond).getNorm();
                if (normSpeed < 0.8 || !DriverStation.isAutonomous()) {
                    visionMeasurementConsumer.accept(pose, estPose.timestampSeconds, stddevs);
                }
            }

            for (EstimatedRobotPose trigPose : trigPoses) {
                Pose2d pose = trigPose.estimatedPose.toPose2d();
                latestUsedTrigPoses[i] = trigPose.estimatedPose;

                double normSpeed = new Translation2d(chassisSpeedsSupplier.get().vxMetersPerSecond,
                        chassisSpeedsSupplier.get().vyMetersPerSecond).getNorm();
                if (normSpeed < 2.0 || !DriverStation.isAutonomous()) {
                    preciseVisionMeasurementConsumer.accept(pose, trigPose.timestampSeconds,
                            SINGLE_TAG_PRECISE_STD_DEVS);
                }
            }
        }
    }

    @Log
    @Override
    public Pose3d[] getCameraPoses() {
        if (poseEstimator == null) {
            return new Pose3d[] { new Pose3d() };
        }
        List<Pose3d> poses = new ArrayList<Pose3d>();
        for (Transform3d transform : ROBOT_TO_CAMS) {
            poses.add(new Pose3d(poseEstimator.getEstimatedPosition()).plus(transform)
                    .plus(new Transform3d(0, 0, 0, new Rotation3d(0, 0, Math.PI))));
        }
        Pose3d[] poseArray = new Pose3d[poses.size()];
        return poses.toArray(poseArray);
    }

    @Override
    public Pose3d[] getAprilTagPoses() {
        List<Pose3d> poses = new ArrayList<Pose3d>();
        for (AprilTag tag : field.getTags()) {
            poses.add(tag.pose);
        }
        Pose3d[] poseArray = new Pose3d[poses.size()];
        return poses.toArray(poseArray);
    }

    @Override
    public void setPoseEstimator(SwerveDrivePoseEstimator poseEstimator) {
        this.poseEstimator = poseEstimator;
    }

    @Override
    public void setVisionMeasurementConsumer(TriConsumer<Pose2d, Double, Matrix<N3, N1>> visionMeasurementConsumer) {
        this.visionMeasurementConsumer = visionMeasurementConsumer;
    }

    @Override
    public void setPreciseVisionMeasurementConsumer(
            TriConsumer<Pose2d, Double, Matrix<N3, N1>> preciseVisionMeasurementConsumer) {
        this.preciseVisionMeasurementConsumer = preciseVisionMeasurementConsumer;
    }

    @Override
    public void setSimPoseSupplier(Supplier<Pose2d> simPoseSupplier) {
        this.simPoseSupplier = simPoseSupplier;
    }

    @Override
    public void setChassisSpeedsSupplier(Supplier<ChassisSpeeds> chassisSpeedsSupplier) {
        this.chassisSpeedsSupplier = chassisSpeedsSupplier;
    }

    @Override
    public void setHeadingSupplier(Supplier<Rotation2d> headingSupplier) {
        this.headingSupplier = headingSupplier;
    }

    @Log
    @Override
    public Pose3d[] getEstimatedRobotPoses() {
        return new Pose3d[] {
                camBackLeftBack.getLoggedEstimatedRobotPose(),
                camBackLeftLeft.getLoggedEstimatedRobotPose(),
                camBackRightBack.getLoggedEstimatedRobotPose(),
                camBackRightRight.getLoggedEstimatedRobotPose()
        };
    }

    @Log
    @Override
    public Pose3d[] getEstimatedPreciseRobotPoses() {
        return new Pose3d[] {
                camBackLeftBack.getLoggedEstimatedTrigRobotPose(),
                camBackLeftLeft.getLoggedEstimatedTrigRobotPose(),
                camBackRightBack.getLoggedEstimatedTrigRobotPose(),
                camBackRightRight.getLoggedEstimatedTrigRobotPose()
        };
    }

    @Log
    @Override
    public Pose3d[] getLastUsedRobotPoses() {
        return latestUsedPoses.clone();
    }

    @Log
    @Override
    public Pose3d[] getLastUsedPreciseRobotPoses() {
        return latestUsedTrigPoses.clone();
    }

    @Log
    @Override
    public Pose3d[] getDetectedAprilTags() {
        Pose3d[][] detectedTags = {
                camBackLeftBack.getLoggedDetectedAprilTags(),
                camBackLeftLeft.getLoggedDetectedAprilTags(),
                camBackRightBack.getLoggedDetectedAprilTags(),
                camBackRightRight.getLoggedDetectedAprilTags()
        };

        int totalSize = 0;
        for (Pose3d[] tags : detectedTags) {
            totalSize += tags.length;
        }

        Pose3d[] result = new Pose3d[totalSize];
        for (int i = 0; i < totalSize; i++) {
            result[i] = Pose3d.kZero;
        }

        int index = 0;
        for (Pose3d[] tags : detectedTags) {
            for (Pose3d tag : tags) {
                result[index++] = tag;
            }
        }

        return result;
    }
}
