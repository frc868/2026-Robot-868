package frc.robot;


import static edu.wpi.first.units.Units.RotationsPerSecond;

import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.Hopper.Feeder;
import frc.robot.subsystems.Hopper.Hopper;
import frc.robot.subsystems.Intake.IntakeLinear;
import frc.robot.subsystems.Intake.IntakeRollers;
import frc.robot.subsystems.Turret.Flywheel;
import frc.robot.subsystems.Turret.Rotation;

public class Controls {
    public static void configureControls(IntakeRollers intakeRollers, IntakeLinear intakeLinear, Feeder feeder, Hopper hopper, Flywheel flywheel, Rotation rotation, int port){

        CommandXboxController controller = new CommandXboxController(port);
        intakeLinear.setDefaultCommand(intakeLinear.moveToCurrentGoalCommand());
        controller.leftBumper().onTrue(intakeRollers.runRollersCommand());
        controller.rightBumper().onTrue(intakeRollers.reverseRollersCommand());
        controller.leftBumper().onTrue(feeder.runRollersCommand());
        controller.rightBumper().onTrue(feeder.reverseRollersCommand());
        controller.leftBumper().onTrue(hopper.runRollersCommand());
        controller.rightBumper().onTrue(hopper.reverseRollersCommand());
        controller.leftBumper().onTrue(intakeLinear.moveToPositionCommand(() ->IntakeLinear.Constants.POSITIONS.EXTENDED));
        controller.rightBumper().onTrue(intakeLinear.moveToPositionCommand(() ->IntakeLinear.Constants.POSITIONS.STOWED));
        controller.leftBumper().onTrue(flywheel.spinAtVelocityCommand(()->Flywheel.Constants.IDLE_VELOCITY));
        controller.rightBumper().onTrue(flywheel.spinAtVelocityCommand(()->RotationsPerSecond.of(15)));
        controller.leftBumper().onTrue(rotation.moveToPositionCommand(() -> Rotation.Constants.POSITIONS.MINIMUM));
        controller.rightBumper().onTrue(rotation.moveToPositionCommand(() -> Rotation.Constants.POSITIONS.MAXIMUM));

    }
}

