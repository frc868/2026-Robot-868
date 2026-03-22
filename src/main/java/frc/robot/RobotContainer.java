// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.io.IOException;

import org.json.simple.parser.ParseException;

import com.ctre.phoenix6.SignalLogger;
import com.techhounds.houndutil.houndauto.AutoManager;
import com.techhounds.houndutil.houndlib.PositionTracker;
import com.techhounds.houndutil.houndlog.LoggingManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.subsystems.Climber;
import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.Feeder;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.ShooterHood;
import frc.robot.subsystems.ShotCalculator;
import frc.robot.subsystems.Spindex;
import frc.robot.subsystems.Superstructure;
import frc.robot.subsystems.Turret;
import frc.robot.subsystems.Vision;

public class RobotContainer {
    /** The robot's subsystem position tracker */
    PositionTracker positionTracker = new PositionTracker();

    @Log(groups = "subsystems")
    Drivetrain drivetrain = new Drivetrain();
    @Log(groups = "subsystems")
    Vision vision = new Vision();
    @Log(groups = "subsystems")
    Turret turret = new Turret(positionTracker, drivetrain);
    @Log(groups = "subsystems")
    ShooterHood shooterHood = new ShooterHood(positionTracker, turret);
    @Log(groups = "subsystems")
    Shooter shooter = new Shooter();
    @Log(groups = "subsystems")
    Spindex spindex = new Spindex();
    @Log(groups = "subsystems")
    Intake intake = new Intake();
    @Log(groups = "subsystems")
    Feeder feeder = new Feeder();
    @Log(groups = "subsystems")
    Climber climber = null;
    @Log(groups = "subsystems")
    ShotCalculator shotCalculator = new ShotCalculator(drivetrain, turret, shooter);
    @Log(groups = "subsystems")
    Superstructure superstructure = new Superstructure(climber, drivetrain, feeder, intake, shooter, shooterHood,
            spindex, turret, shotCalculator);
    @Log
    HoundBrian houndbrian = new HoundBrian(climber, drivetrain, intake, turret, shooterHood, shooter, spindex);
    @Log
    MatchTimer matchTimer = new MatchTimer();

    @Log(groups = "components")
    private Pose3d climberInside = new Pose3d(-0.28025533961921, -0.09356660326695, .25, new Rotation3d());
    @Log(groups = "components")
    private Pose3d climberOutside = new Pose3d(-0.23136033961920, -0.09357930326688, .25, new Rotation3d());

    public RobotContainer() {
        LoggingManager.getInstance().registerObject(this);
        if (RobotBase.isReal()) {
            SignalLogger.enableAutoLogging(true);
            DataLogManager.logNetworkTables(true);
            DriverStation.startDataLog(DataLogManager.getLog());
            DataLogManager.start();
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

    private void configureBindings() {
        Controls.configureControls(drivetrain, feeder, intake, shooter, shooterHood, spindex, superstructure, turret,
                Constants.Controls.VIRPIL_DRIVER_PORT, shotCalculator, climber);
        // Controls.configureManualControls(drivetrain, feeder, intake, shooter,
        // shooterHood, spindex, superstructure,
        // turret, Constants.Controls.XBOX_MANUAL_PORT);
        Controls.configureTestingControls(drivetrain, feeder, intake, shooter, shooterHood, spindex, superstructure,
                turret, Constants.Controls.XBOX_TESTING_PORT);
    }

    public void configureAuto() {
        try {
            // AutoManager.getInstance().addRoutine(Autos.LeftSideTwoTrench(drivetrain,
            // superstructure, intake));
            AutoManager.getInstance().addRoutine(Autos.LeftSideSlow(drivetrain, superstructure, intake));
            AutoManager.getInstance().addRoutine(Autos.Shoot_Preloads(drivetrain, superstructure));
            AutoManager.getInstance().addRoutine(Autos.Depot(drivetrain, superstructure, intake));
            AutoManager.getInstance().addRoutine(Autos.Depot_NeutralPass(drivetrain, superstructure, intake));
            AutoManager.getInstance().addRoutine(Autos.Depot_Neutral_BumpShoot(drivetrain, superstructure, intake));
            // AutoManager.getInstance().addRoutine(Autos.Blue_MID_Depot_HPS_Auto_IN(drivetrain));
            AutoManager.getInstance().addRoutine(Autos.LeftSide(drivetrain, superstructure, intake));
            AutoManager.getInstance().addRoutine(Autos.RightSide(drivetrain, superstructure, intake));
            // AutoManager.getInstance().addRoutine(Autos.wheelRadiusCharacterization(drivetrain));
            // AutoManager.getInstance().addRoutine(Autos.HPS_Dub_Swipe(drivetrain,
            // superstructure, intake, shooterHood));
            // AutoManager.getInstance().addRoutine(Autos.Depot_Dub_Swipe(drivetrain,
            // superstructure, intake, shooterHood));
        } catch (IOException | ParseException e) {
            throw new RuntimeException("Could not create trajectories.");
        }
    }
}
