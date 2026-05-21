package frc.robot;


import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.*;

public class Controls {
    public static void configureControls(IntakeRollers intake,int port){
        CommandXboxController controller = new CommandXboxController(port);
        intake.setDefaultCommand(intake.coastRollersCommand());
        controller.leftBumper().whileTrue(intake.runRollersCommand());
        controller.rightBumper().whileTrue(intake.reverseRollersCommand());
    }
}

