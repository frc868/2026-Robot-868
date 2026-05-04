// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.Constants.Controls.*;

import java.io.IOException;

import org.json.simple.parser.ParseException;

import com.ctre.phoenix6.SignalLogger;
import com.techhounds.houndutil.houndauto.AutoManager;
import com.techhounds.houndutil.houndlog.LogProfiles;
import com.techhounds.houndutil.houndlog.LoggingManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.SendableLog;
import com.techhounds.houndutil.houndlog.loggers.BooleanLogItem;
import com.techhounds.houndutil.houndlog.loggers.LogGroup;

import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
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
    ShotCalculator shotCalculator = new ShotCalculator(drivetrain, shooter, turret);
    @Log(groups = "subsystems")
    Superstructure superstructure = new Superstructure(drivetrain, feeder, intake, shooter, shooterHood,
            hopper, turret, shotCalculator);
    @Log
    HoundBrian houndbrian = new HoundBrian(drivetrain, intake, turret, shooterHood);
    @Log
    MatchTimer matchTimer = new MatchTimer();

    @SendableLog
    CommandScheduler commandScheduler = CommandScheduler.getInstance();

    /** Intialize the robot */

    public RobotContainer() {
        LoggingManager.getInstance().registerObject(this);
        LoggingManager.getInstance().addGroup(new LogGroup("roboRIO", LogProfiles.logRobotController()));
        LoggingManager.getInstance().addLogger(new BooleanLogItem("isDSAttached", DriverStation::isDSAttached));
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

        RobotController.setBrownoutVoltage(Volts.of(6.0));
    }

    /** Configure the driver controls */
    private void configureBindings() {
        Controls.configureControls(drivetrain, feeder, intake, shooter, shooterHood, hopper, superstructure,
                turret, shotCalculator, VIRPIL_DRIVER_PORT);
        // Controls.configureManualControls(climber, drivetrain, feeder, intake,
        // shooter, shooterHood, hopper,
        // superstructure, turret, shotCalculator, XBOX_MANUAL_PORT);
        Controls.configureTestingControls(drivetrain, feeder, intake, shooter, shooterHood, hopper,
                superstructure, turret, shotCalculator, XBOX_TESTING_PORT);
    }

    /** Register all auto routines with the {@link AutoManager} */
    public void configureAuto() {
        try {
            AutoManager.getInstance()
                    .addRoutine(Autos.Depot(drivetrain, superstructure, intake))
                    // .addRoutine(Autos.Two_Swipe_Left_Trench(drivetrain, superstructure, intake, shooterHood))
                    // .addRoutine(Autos.Two_Swipe_Right_Trench(drivetrain, superstructure, intake, shooterHood))
                    // .addRoutine(Autos.Neutral_Passing_Right(drivetrain, superstructure, intake, shotCalculator,
                    //         shooterHood))
                    // .addRoutine(Autos.One_Swipe_Right(drivetrain, superstructure, intake))
                    .addRoutine(Autos.One_Swipe_Left_Depot(drivetrain, superstructure, intake))
                    // .addRoutine(Autos.One_Swipe_Left(drivetrain, superstructure, intake))
                    // .addRoutine(Autos.wheelRadiusCharacterization(drivetrain))
                    .addRoutine(Autos.Two_Swipe_Left_Bump(drivetrain, superstructure, intake, shooterHood, turret))
                    .addRoutine(Autos.Two_Swipe_Right_Bump(drivetrain, superstructure, intake, shooterHood, turret))
                    .addRoutine(Autos.Shoot_Preloads(superstructure))
                    .addRoutine(Autos.One_Swipe_Left_Depot_OOTW(drivetrain, superstructure, intake, Seconds.of(1.0)))
                    .addRoutine(Autos.One_Swipe_Left_Depot_OOTW(drivetrain, superstructure, intake, Seconds.of(1.5)))
                    .addRoutine(Autos.One_Swipe_Left_Depot_OOTW(drivetrain, superstructure, intake, Seconds.of(2.0)))
                    .addRoutine(Autos.One_Swipe_Left_Depot_OOTW(drivetrain, superstructure, intake, Seconds.of(2.5)))
                    .addRoutine(Autos.One_Swipe_Left_Depot_OOTW(drivetrain, superstructure, intake, Seconds.of(3.0)))
                    .addRoutine(Autos.One_Swipe_Left_Depot_OOTW(drivetrain, superstructure, intake, Seconds.of(4.0)))
                    .addRoutine(Autos.One_Swipe_Left_Depot_OOTW(drivetrain, superstructure, intake, Seconds.of(5.0)))
                    .addRoutine(Autos.One_Swipe_Left_Depot_OOTW(drivetrain, superstructure, intake, Seconds.of(6.0)))
                    // .addRoutine(Autos.One_Swipe_Left_Depot_OOTW_Neutral(drivetrain, superstructure, intake, Seconds.of(1.0)))
                    // .addRoutine(Autos.One_Swipe_Left_Depot_OOTW_Neutral(drivetrain, superstructure, intake, Seconds.of(1.5)))
                    // .addRoutine(Autos.One_Swipe_Left_Depot_OOTW_Neutral(drivetrain, superstructure, intake, Seconds.of(2.0)))
                    // .addRoutine(Autos.One_Swipe_Left_Depot_OOTW_Neutral(drivetrain, superstructure, intake, Seconds.of(2.5)))
                    // .addRoutine(Autos.One_Swipe_Left_Depot_OOTW_Neutral(drivetrain, superstructure, intake, Seconds.of(3.0)))
                    // .addRoutine(Autos.One_Swipe_Left_Depot_OOTW_Neutral(drivetrain, superstructure, intake, Seconds.of(4.0)))
                    // .addRoutine(Autos.One_Swipe_Left_Depot_OOTW_Neutral(drivetrain, superstructure, intake, Seconds.of(5.0)))
                    // .addRoutine(Autos.One_Swipe_Left_Depot_OOTW_Neutral(drivetrain, superstructure, intake, Seconds.of(6.0)))
                    .addRoutine(Autos.One_Swipe_Left_OOTW(drivetrain, superstructure, intake, shooterHood, Seconds.of(1.0)))
                    .addRoutine(Autos.One_Swipe_Left_OOTW(drivetrain, superstructure, intake, shooterHood, Seconds.of(1.5)))
                    .addRoutine(Autos.One_Swipe_Left_OOTW(drivetrain, superstructure, intake, shooterHood, Seconds.of(2.0)))
                    .addRoutine(Autos.One_Swipe_Left_OOTW(drivetrain, superstructure, intake, shooterHood, Seconds.of(2.5)))
                    .addRoutine(Autos.One_Swipe_Left_OOTW(drivetrain, superstructure, intake, shooterHood, Seconds.of(3.0)))
                    .addRoutine(Autos.One_Swipe_Left_OOTW(drivetrain, superstructure, intake, shooterHood, Seconds.of(4.0)))
                    .addRoutine(Autos.One_Swipe_Left_OOTW(drivetrain, superstructure, intake, shooterHood, Seconds.of(5.0)))
                    .addRoutine(Autos.One_Swipe_Left_OOTW(drivetrain, superstructure, intake, shooterHood, Seconds.of(6.0)))
                    .addRoutine(Autos.One_Swipe_Right_OOTW(drivetrain, superstructure, intake, shooterHood, Seconds.of(1.0)))
                    .addRoutine(Autos.One_Swipe_Right_OOTW(drivetrain, superstructure, intake, shooterHood, Seconds.of(1.5)))
                    .addRoutine(Autos.One_Swipe_Right_OOTW(drivetrain, superstructure, intake, shooterHood, Seconds.of(2.0)))
                    .addRoutine(Autos.One_Swipe_Right_OOTW(drivetrain, superstructure, intake, shooterHood, Seconds.of(2.5)))
                    .addRoutine(Autos.One_Swipe_Right_OOTW(drivetrain, superstructure, intake, shooterHood, Seconds.of(3.0)))
                    .addRoutine(Autos.One_Swipe_Right_OOTW(drivetrain, superstructure, intake, shooterHood, Seconds.of(4.0)))
                    .addRoutine(Autos.One_Swipe_Right_OOTW(drivetrain, superstructure, intake, shooterHood, Seconds.of(5.0)))
                    .addRoutine(Autos.One_Swipe_Right_OOTW(drivetrain, superstructure, intake, shooterHood, Seconds.of(6.0)));
        } catch (IOException | ParseException e) {
            throw new RuntimeException("Could not create trajectories.");
        }
    }
}
