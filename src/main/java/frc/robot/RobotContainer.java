// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static frc.robot.Constants.Controls.*;

import java.io.IOException;

import org.json.simple.parser.ParseException;

import com.ctre.phoenix6.SignalLogger;
import com.techhounds.houndutil.houndauto.AutoManager;
import com.techhounds.houndutil.houndlog.LoggingManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.SendableLog;

import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.Climber;
import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.Feeder;
import frc.robot.subsystems.Hopper;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.ShooterHood;
import frc.robot.subsystems.ShotCalculator;
import frc.robot.subsystems.Superstructure;
import frc.robot.subsystems.Turret;
import frc.robot.subsystems.Vision;

/** The initialization code for the robot */
public class RobotContainer {
    @Log(groups = "subsystems")
    Drivetrain drivetrain = new Drivetrain();
    @Log(groups = "subsystems")
    Vision vision = new Vision();
    @Log(groups = "subsystems")
    Turret turret = new Turret(drivetrain);
    @Log(groups = "subsystems")
    ShooterHood shooterHood = new ShooterHood(turret);
    @Log(groups = "subsystems")
    Shooter shooter = new Shooter();
    @Log(groups = "subsystems")
    Hopper hopper = new Hopper();
    @Log(groups = "subsystems")
    Intake intake = new Intake();
    @Log(groups = "subsystems")
    Feeder feeder = new Feeder();
    @Log(groups = "subsystems")
    Climber climber = null;
    @Log(groups = "subsystems")
    ShotCalculator shotCalculator = new ShotCalculator(drivetrain, shooter, turret);
    @Log(groups = "subsystems")
    Superstructure superstructure = new Superstructure(climber, drivetrain, feeder, intake, shooter, shooterHood,
            hopper, turret, shotCalculator);
    @Log
    HoundBrian houndbrian = new HoundBrian(climber, drivetrain, intake, turret, shooterHood);
    @Log
    MatchTimer matchTimer = new MatchTimer();

    @SendableLog
    CommandScheduler commandScheduler = CommandScheduler.getInstance();

    /** Intialize the robot */
    public RobotContainer() {
        LoggingManager.getInstance().registerObject(this);
        if (RobotBase.isReal()) { // if real
            SignalLogger.enableAutoLogging(true);
            DataLogManager.logNetworkTables(true);
            DriverStation.startDataLog(DataLogManager.getLog());
            DataLogManager.start();
        } else { // if sim
            DriverStation.silenceJoystickConnectionWarning(true);
        }

        vision.setSimPoseSupplier(drivetrain.swerve::getSimPose);
        vision.setPoseEstimator(drivetrain.swerve.getPoseEstimator());
        vision.setChassisSpeedsSupplier(drivetrain.swerve::getChassisSpeeds);
        vision.setHeadingSupplier(drivetrain.swerve::getRotation);
        vision.setVisionMeasurementConsumer(drivetrain.swerve::addVisionMeasurement);
        vision.setPreciseVisionMeasurementConsumer(drivetrain.swerve::addPreciseVisionMeasurement);

        configureBindings();
        configureAuto();
    }

    /** Configure the driver controls */
    private void configureBindings() {
        Controls.configureControls(climber, drivetrain, feeder, intake, shooter, shooterHood, hopper, superstructure,
                turret, shotCalculator, VIRPIL_DRIVER_PORT);
        // Controls.configureManualControls(climber, drivetrain, feeder, intake,
        // shooter, shooterHood, hopper,
        // superstructure, turret, shotCalculator, XBOX_MANUAL_PORT);
        Controls.configureTestingControls(climber, drivetrain, feeder, intake, shooter, shooterHood, hopper,
                superstructure, turret, shotCalculator, XBOX_TESTING_PORT);
    }

    /** Register all auto routines with the {@link AutoManager} */
    public void configureAuto() {
        try {
            AutoManager.getInstance().addRoutine(Autos.Test(drivetrain, superstructure));
            AutoManager.getInstance().addRoutine(
                    Autos.Neutral_Passing_Right(drivetrain, superstructure, intake, shotCalculator, shooterHood));
            AutoManager.getInstance().addRoutine(Autos.One_Swipe_Right(drivetrain, superstructure, intake));
            AutoManager.getInstance().addRoutine(Autos.One_Swipe_Left(drivetrain, superstructure, intake));
            AutoManager.getInstance().addRoutine(Autos.wheelRadiusCharacterization(drivetrain));
            AutoManager.getInstance()
                    .addRoutine(Autos.Two_Swipe_Left(drivetrain, superstructure, intake, shooterHood, turret));
            AutoManager.getInstance()
                    .addRoutine(Autos.Two_Swipe_Right(drivetrain, superstructure, intake, shooterHood, turret));
            AutoManager.getInstance().addRoutine(Autos.Shoot_Preloads(superstructure));
            AutoManager.getInstance().addRoutine(Autos.LeftSide(drivetrain, superstructure, intake));
            AutoManager.getInstance().addRoutine(Autos.RightSide(drivetrain, superstructure, intake));
        } catch (IOException | ParseException e) {
            throw new RuntimeException("Could not create trajectories.");
        }
    }
}
