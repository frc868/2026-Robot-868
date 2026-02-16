package frc.robot;

import static edu.wpi.first.units.Units.RadiansPerSecond;

import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.Shooter;

public class Controls {
    public static void configureControls(Shooter shooter){ {
        CommandXboxController controller = new CommandXboxController(0);
        
        shooter.setDefaultCommand(shooter.spinAtVelocityCommand(()->RadiansPerSecond.of(-200.0)));

        controller.a().whileTrue(shooter.spinAtVelocityCommand(()->RadiansPerSecond.of(200.0)));
    }
}
}
