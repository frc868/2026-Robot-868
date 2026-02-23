// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.SignalLogger;
import com.techhounds.houndutil.houndlib.oi.CommandVirpilJoystick;
import com.techhounds.houndutil.houndlog.LoggingManager;
import com.techhounds.houndutil.houndlog.annotations.Log;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.Vision;

public class RobotContainer {
    @Log(groups = "subsystems")
    Drivetrain drivetrain = new Drivetrain();
    @Log(groups = "subsystems")
    Vision vision = new Vision();
    
    @Log(groups = "components")
    private Pose3d shooter = new Pose3d(-0.15439183211053 , 0.12445935779643, 0.32385, new Rotation3d());
    @Log(groups = "components")
    private Pose3d shooterHood = new Pose3d(-0.26375192215133, 0.12451491472789, 0.43833387412632, new Rotation3d());
    @Log(groups = "components")
    private Pose3d intake = new Pose3d(0.3415501645, -0.00974660326693, 0.27139436637091, new Rotation3d());
    @Log(groups = "components")
    private Pose3d spindex = new Pose3d(0.03625566865973, 0.01565339673307, 0.1333514, new Rotation3d());
    @Log(groups = "components")
    private Pose3d climberInside = new Pose3d(-0.28025533961921, -0.09356660326695, .25, new Rotation3d());
    @Log(groups = "components")
    private Pose3d climberOutside = new Pose3d(-0.23136033961920, -0.09357930326688, .25, new Rotation3d());

    public RobotContainer() {
        LoggingManager.getInstance().registerObject(this);
        DataLogManager.logNetworkTables(true);
        DriverStation.startDataLog(DataLogManager.getLog());
        DataLogManager.start();
        SignalLogger.enableAutoLogging(false);

        vision.setSimPoseSupplier(drivetrain.swerve::getSimPose);
        vision.setPoseEstimator(drivetrain.swerve.getPoseEstimator());
        vision.setChassisSpeedsSupplier(drivetrain.swerve::getChassisSpeeds);
        vision.setHeadingSupplier(drivetrain.swerve::getRotation);
        vision.setVisionMeasurementConsumer(drivetrain.swerve::addVisionMeasurement);
        vision.setPreciseVisionMeasurementConsumer(drivetrain.swerve::addPreciseVisionMeasurement);

        configureBindings();
    }

    private void configureBindings() {
        CommandVirpilJoystick joystick = new CommandVirpilJoystick(0);

        drivetrain.setDefaultCommand(drivetrain.teleopDriveCommand(() -> -joystick.getY(), () -> -joystick.getX(),
                () -> -joystick.getTwist()));

        joystick.redButton().whileTrue(drivetrain.wheelLockCommand());
    }

    public Command getAutonomousCommand() {
        return Commands.print("No autonomous command configured");
    }
}
