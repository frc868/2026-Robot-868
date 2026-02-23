package frc.robot;

import static edu.wpi.first.units.Units.Radians;

import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.Turret;

public class Controls {
    public static void configureControls(Turret turret){ {
        CommandXboxController controller = new CommandXboxController(0);
        
        turret.setDefaultCommand(turret.moveToArbitraryPositionCommand(()->Radians.of(-2.0)));

        controller.a().whileTrue(turret.moveToArbitraryPositionCommand(()->Radians.of(2)));
    }
}
}
