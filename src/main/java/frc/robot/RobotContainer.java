// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.SignalLogger;
import com.techhounds.houndutil.houndlib.oi.CommandVirpilJoystick;
import com.techhounds.houndutil.houndlog.LoggingManager;
import com.techhounds.houndutil.houndlog.annotations.Log;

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
