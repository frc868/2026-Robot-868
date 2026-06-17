package frc.robot.subsystems;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

public class Drivetrain {
    
    public static final class Constants {
        
    }
    private Pose2d driveTrainPose = new Pose2d(1,1,new Rotation2d());
    public Drivetrain (){

    }
    public Pose2d getPose() {
        return driveTrainPose;
    }
    public Command setPose(Pose2d newPose) {
        return Commands.runOnce(() -> driveTrainPose = newPose);
    }
}