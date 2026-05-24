package frc.robot;


import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.*;

public class Controls {
    public static void configureControls(IntakeRollers intakeRollers,IntakeLinear intakeLinear,int port){
        CommandXboxController controller = new CommandXboxController(port);
        intakeRollers.setDefaultCommand(intakeRollers.stopRollersCommand());
        //intakeLinear.setDefaultCommand(intakeLinear.moveToCurrentGoalCommand());
        // controller.leftBumper().onTrue(intakeLinear.setGoalCommand(()->IntakeLinear.Constants.POSITIONS.EXTENDED.position));
        // controller.rightBumper().onTrue(intakeLinear.setGoalCommand(()->IntakeLinear.Constants.POSITIONS.STOWED.position));
        controller.leftBumper().onTrue(intakeLinear.moveToPositionCommand(()->IntakeLinear.Constants.POSITIONS.EXTENDED));
        controller.rightBumper().onTrue(intakeLinear.moveToPositionCommand(()->IntakeLinear.Constants.POSITIONS.STOWED));
    }
}

