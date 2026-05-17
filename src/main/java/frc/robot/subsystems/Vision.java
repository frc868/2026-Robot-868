package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.Vision.Constants.*;

import java.util.function.Supplier;

import com.techhounds.houndutil.houndlib.vision.AprilTagPhotonCamera;
import com.techhounds.houndutil.houndlib.vision.AprilTagPhotonCameraGroup;
import com.techhounds.houndutil.houndlib.vision.AprilTagPhotonCamera.PhotonCameraConstants;
import com.techhounds.houndutil.houndlib.TriConsumer;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/** The robot's vision subsystem for x, y positioning. */
@LoggedObject
public class Vision extends SubsystemBase {
    public static final class Constants {
        /**
         * The transformations from the center of the robot to each camera's sensor
         * center.
         */
        public static final Transform3d[] ROBOT_TO_CAMS = new Transform3d[] {
                // Back left corner back-facing camera
                new Transform3d(
                        new Translation3d(
                                Inches.of(-11.25),
                                Inches.of(12.75),
                                Inches.of(15.25)),
                        new Rotation3d(
                                Degrees.of(0.0),
                                Degrees.of(-20.0),
                                Degrees.of(-145.0))),
                // Back left corner left-facing camera
                new Transform3d(
                        new Translation3d(
                                Inches.of(1.5),
                                Inches.of(14.0),
                                Inches.of(14.5)),
                        new Rotation3d(
                                Degrees.of(0.0),
                                Degrees.of(-20.0),
                                Degrees.of(90.0))),
                // Back right corner back-facing camera
                new Transform3d(
                        new Translation3d(
                                Inches.of(-6.25),
                                Inches.of(-9.0),
                                Inches.of(15.25)),
                        new Rotation3d(
                                Degrees.of(0.0),
                                Degrees.of(-20.0),
                                Degrees.of(150.0))),
                // Back right corner right-facing camera
                new Transform3d(
                        new Translation3d(
                                Inches.of(-5.25),
                                Inches.of(-13.0),
                                Inches.of(15.25)),
                        new Rotation3d(
                                Degrees.of(0.0),
                                Degrees.of(-20.0),
                                Degrees.of(-90.0)))
        };

        /** The constants for all cameras. */
        public static final PhotonCameraConstants CAMERA_CONSTANTS = new PhotonCameraConstants();
        static {
            CAMERA_CONSTANTS.WIDTH = 1600;
            CAMERA_CONSTANTS.HEIGHT = 1304;
            CAMERA_CONSTANTS.FOV = 92.0;
            CAMERA_CONSTANTS.FPS = 30.0;
            CAMERA_CONSTANTS.AVG_LATENCY = 30;
            CAMERA_CONSTANTS.STDDEV_LATENCY = 15;
            CAMERA_CONSTANTS.TRIG_POSE_REJECT_DIST = Meters.of(4.0);
            CAMERA_CONSTANTS.MIN_POSE_REJECT_HEIGHT = Meters.of(1.0).unaryMinus();
            CAMERA_CONSTANTS.MAX_POSE_REJECT_HEIGHT = Meters.of(1.0);
            CAMERA_CONSTANTS.TAG_LAYOUT = AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);
        }

        /**
         * The standard deviations (x, y, theta) for vision measurements with multiple
         * AprilTags.
         */
        public static final Matrix<N3, N1> SINGLE_TAG_STD_DEVS = VecBuilder.fill(0.5, 0.5, Double.MAX_VALUE);
        /**
         * The standard deviations (x, y, theta) for vision measurements with only one
         * AprilTag.
         */
        public static final Matrix<N3, N1> MULTI_TAG_STD_DEVS = VecBuilder.fill(0.15, 0.15, Double.MAX_VALUE);
        /**
         * The standard deviations (x, y, theta) for vision measurements with multiple
         * AprilTags during teleop.
         */
        public static final Matrix<N3, N1> MULTI_TAG_TELEOP_STD_DEVS = VecBuilder.fill(0.15, 0.15, Double.MAX_VALUE);
        /**
         * The standard deviations (x, y, theta) for trig vision measurements with only
         * one AprilTag.
         */
        public static final Matrix<N3, N1> SINGLE_TAG_PRECISE_STD_DEVS = VecBuilder.fill(0.15, 0.15, Double.MAX_VALUE);

        /**
         * The max speed the robot can be travelling and still provide pose estimates.
         */
        public static final LinearVelocity MAX_POSE_ESTIMATION_SPEED = MetersPerSecond.of(0.8);
        /**
         * The max speed the robot can be travelling and still provide trig pose
         * estimates.
         */
        public static final LinearVelocity MAX_PRECISE_POSE_ESTIMATION_SPEED = MetersPerSecond.of(2.0);
    }

    /** A ThriftyCam on the back left of the robot, facing backwards. */
    private final AprilTagPhotonCamera camBackLeftBack = new AprilTagPhotonCamera("backLeftBack", ROBOT_TO_CAMS[0],
            CAMERA_CONSTANTS, 0.2, 0.1);

    /** A ThriftyCam on the back left of the robot, facing left. */
    private final AprilTagPhotonCamera camBackLeftLeft = new AprilTagPhotonCamera("backLeftLeft", ROBOT_TO_CAMS[1],
            CAMERA_CONSTANTS, 0.2, 0.1);

    /** A ThriftyCam on the back right of the robot, facing backwards. */
    private final AprilTagPhotonCamera camBackRightBack = new AprilTagPhotonCamera("backRightBack", ROBOT_TO_CAMS[2],
            CAMERA_CONSTANTS, 0.2, 0.1);

    /** A ThriftyCam on the back right of the robot, facing right. */
    private final AprilTagPhotonCamera camBackRightRight = new AprilTagPhotonCamera("backRightRight", ROBOT_TO_CAMS[3],
            CAMERA_CONSTANTS, 0.2, 0.1);

    /** A group of all the cameras. */
    @Log
    private final AprilTagPhotonCameraGroup cameraGroup;

    /**
     * Initialize the vision subsystem.
     * 
     * @param headingSupplier                  a supplier of the robot chassis'
     *                                         heading
     * @param chassisSpeedsSupplier            a supplier of the robot chassis'
     *                                         speeds
     * @param simPoseSupplier                  a supplier of the robot's sim pose
     * @param poseEstimator                    the robot's pose estimator
     * @param visionMeasurementConsumer        a consumer of vision measurements
     * @param preciseVisionMeasurementConsumer a consumer of trig vision
     *                                         measurements
     */
    public Vision(
            Supplier<Rotation2d> headingSupplier,
            Supplier<ChassisSpeeds> chassisSpeedsSupplier,
            Supplier<Pose2d> simPoseSupplier,
            SwerveDrivePoseEstimator poseEstimator,
            TriConsumer<Pose2d, Double, Matrix<N3, N1>> visionMeasurementConsumer,
            TriConsumer<Pose2d, Double, Matrix<N3, N1>> preciseVisionMeasurementConsumer) {

        cameraGroup = new AprilTagPhotonCameraGroup(
                CAMERA_CONSTANTS.TAG_LAYOUT,
                headingSupplier,
                chassisSpeedsSupplier,
                simPoseSupplier,
                poseEstimator,
                visionMeasurementConsumer,
                preciseVisionMeasurementConsumer,
                SINGLE_TAG_STD_DEVS,
                MULTI_TAG_STD_DEVS,
                MULTI_TAG_TELEOP_STD_DEVS,
                SINGLE_TAG_PRECISE_STD_DEVS,
                MAX_POSE_ESTIMATION_SPEED,
                MAX_PRECISE_POSE_ESTIMATION_SPEED,
                camBackLeftBack,
                camBackLeftLeft,
                camBackRightBack,
                camBackRightRight);
    }

    /** Periodically update vision estimates. */
    @Override
    public void periodic() {
        cameraGroup.updateVisionEstimates();
    }

    /** Periodically update the sim. */
    @Override
    public void simulationPeriodic() {
        cameraGroup.updateSim();
    }
}