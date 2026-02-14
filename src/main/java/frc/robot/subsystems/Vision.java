package frc.robot.subsystems;

import java.util.function.Supplier;

import com.techhounds.houndutil.houndlib.TriConsumer;
import com.techhounds.houndutil.houndlib.subsystems.BaseVision;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Vision extends SubsystemBase implements BaseVision {

    @Override
    public void updateVisionEstimates() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'updateVisionEstimates'");
    }

    @Override
    public Pose3d[] getCameraPoses() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'getCameraPoses'");
    }

    @Override
    public Pose3d[] getAprilTagPoses() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'getAprilTagPoses'");
    }

    @Override
    public void setPoseEstimator(SwerveDrivePoseEstimator poseEstimator) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'setPoseEstimator'");
    }

    @Override
    public void setVisionMeasurementConsumer(TriConsumer<Pose2d, Double, Matrix<N3, N1>> visionMeasurementConsumer) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'setVisionMeasurementConsumer'");
    }

    @Override
    public void setPreciseVisionMeasurementConsumer(
            TriConsumer<Pose2d, Double, Matrix<N3, N1>> preciseVisionMeasurementConsumer) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'setPreciseVisionMeasurementConsumer'");
    }

    @Override
    public void setSimPoseSupplier(Supplier<Pose2d> simPoseSupplier) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'setSimPoseSupplier'");
    }

    @Override
    public void setChassisSpeedsSupplier(Supplier<ChassisSpeeds> chassisSpeedsSupplier) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'setChassisSpeedsSupplier'");
    }

    @Override
    public void setHeadingSupplier(Supplier<Rotation2d> headingSupplier) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'setHeadingSupplier'");
    }

    @Override
    public Pose3d[] getEstimatedRobotPoses() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'getEstimatedRobotPoses'");
    }

    @Override
    public Pose3d[] getEstimatedPreciseRobotPoses() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'getEstimatedPreciseRobotPoses'");
    }

    @Override
    public Pose3d[] getLastUsedRobotPoses() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'getLastUsedRobotPoses'");
    }

    @Override
    public Pose3d[] getLastUsedPreciseRobotPoses() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'getLastUsedPreciseRobotPoses'");
    }

    @Override
    public Pose3d[] getDetectedAprilTags() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'getDetectedAprilTags'");
    }
    
}
