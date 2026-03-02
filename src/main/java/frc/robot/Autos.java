package frc.robot;

import java.io.IOException;

import org.json.simple.parser.ParseException;

import com.pathplanner.lib.path.PathPlannerPath;
import com.techhounds.houndutil.houndauto.AutoRoutine;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Drivetrain;

public class Autos {
    public static AutoRoutine Blue_MID_Depot_HPS_Auto_IN(Drivetrain drivetrain) throws IOException, ParseException {
        // this is just a test and should NOT be used for anything. it can be deleted later
        PathPlannerPath path = PathPlannerPath.fromChoreoTrajectory("Blue_MID_Depot_HPS_Auto_IN");

        Command command = drivetrain.followPathCommand(path);

        return new AutoRoutine("Blue_MID_Depot_HPS_Auto_IN", command);
    }
}
