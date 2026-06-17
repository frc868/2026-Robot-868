// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.SignalLogger;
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
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.Superstructure;
import frc.robot.subsystems.hopper.HopperFeeder;
import frc.robot.subsystems.hopper.HopperFloor;
import frc.robot.subsystems.intake.IntakeLinear;
import frc.robot.subsystems.intake.IntakeRollers;
import frc.robot.subsystems.turret.AngleAdjust;
import frc.robot.subsystems.turret.Flywheel;
import frc.robot.subsystems.turret.Rotation;

public class RobotContainer {
      @SendableLog
      CommandScheduler commandScheduler = CommandScheduler.getInstance();

      @Log(groups = "subsystems")
      Drivetrain drivetrain = new Drivetrain();

      @Log(groups = "subsystems")
      IntakeRollers intakeRollers = new IntakeRollers();

      @Log(groups = "subsystems")
      IntakeLinear intakeLinear = new IntakeLinear();

      @Log(groups = "subsystems")
      HopperFeeder hopperFeeder = new HopperFeeder();

      @Log(groups = "subsystems")
      HopperFloor hopperFloor = new HopperFloor();

      @Log(groups = "subsystems")
      Flywheel flywheel = new Flywheel();

       @Log(groups = "subsystems")
      Rotation rotation = new Rotation();

      @Log(groups = "subsystems")
      AngleAdjust angleAdjust = new AngleAdjust();

      @Log(groups = "subsystems")
      Superstructure superstructure = new Superstructure(drivetrain, intakeLinear, intakeRollers, hopperFeeder, hopperFloor, flywheel, rotation, angleAdjust);




  public RobotContainer() {
      LoggingManager.getInstance().registerObject(this);
      LoggingManager.getInstance().addGroup(new LogGroup("roboRIO", LogProfiles.logRobotController()));
      LoggingManager.getInstance().addLogger(new BooleanLogItem("isDSAttached", DriverStation::isDSAttached));

    if (RobotBase.isReal()) {
      SignalLogger.enableAutoLogging(true);
      DataLogManager.logNetworkTables(true);
      DriverStation.startDataLog(DataLogManager.getLog());
      DataLogManager.start();
    } else {
      DriverStation.silenceJoystickConnectionWarning(true);    
    }


    configureBindings();
    RobotController.setBrownoutVoltage(6.0);
  }

  private void configureBindings() {
    Controls.configureControls(superstructure, drivetrain, intakeRollers, intakeLinear, hopperFeeder, hopperFloor, flywheel, rotation, angleAdjust, 0);
  }

  public Command getAutonomousCommand() {
    return Commands.print("No autonomous command configured");
  }
}
