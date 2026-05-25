package frc.robot;


import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.*;
import frc.robot.subsystems.Intake.IntakeLinear;
import frc.robot.subsystems.Intake.IntakeRollers;

public class Controls {
    public static void configureControls(IntakeRollers intakeRollers,IntakeLinear intakeLinear,int port){

        CommandXboxController controller = new CommandXboxController(port);
        intakeRollers.setDefaultCommand(intakeRollers.runRollersCommand());
        intakeLinear.setDefaultCommand(intakeLinear.moveToCurrentGoalCommand());
        controller.leftBumper().onTrue(intakeLinear.moveToPositionCommand(()->IntakeLinear.Constants.POSITIONS.EXTENDED));
        controller.rightBumper().onTrue(intakeLinear.moveToPositionCommand(()->IntakeLinear.Constants.POSITIONS.STOWED));
        //controller.leftBumper().onTrue(intakeLinear.moveToPositionCommand(()->IntakeLinear.Constants.POSITIONS.EXTENDED));
        //controller.rightBumper().onTrue(intakeLinear.moveToPositionCommand(()->IntakeLinear.Constants.POSITIONS.STOWED));
    }
}

