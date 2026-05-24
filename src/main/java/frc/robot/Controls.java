package frc.robot;

import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.Intake.IntakeRollers;

public class Controls {
    public static void configureControls(IntakeRollers intake, int port){
        CommandXboxController controller = new CommandXboxController(port);
        // intake.setDefaultCommand(intake.stopRollersCommand());
        controller.rightBumper().whileTrue(intake.runRollersCommand());
        controller.leftBumper().whileTrue(intake.reverseRollersCommand());

    }
}
