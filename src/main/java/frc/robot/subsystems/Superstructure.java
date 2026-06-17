package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;

import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.Hopper.HopperFeeder;
import frc.robot.subsystems.Hopper.HopperFloor;
import frc.robot.subsystems.Intake.IntakeLinear;
import frc.robot.subsystems.Intake.IntakeRollers;
import frc.robot.subsystems.Turret.AngleAdjust;
import frc.robot.subsystems.Turret.Flywheel;
import frc.robot.subsystems.Turret.Rotation;

@LoggedObject
public class Superstructure {
    
    Drivetrain drivetrain;
    IntakeLinear intakeLinear;
    IntakeRollers intakeRollers;
    HopperFeeder hopperFeeder;
    HopperFloor hopperFloor;
    Flywheel flywheel;
    Rotation rotation;
    AngleAdjust angleAdjust;
    public Superstructure(Drivetrain drivetrain, IntakeLinear intakeLinear, IntakeRollers intakeRollers, HopperFeeder hopperFeeder, HopperFloor hopperFloor, Flywheel flywheel, Rotation rotation, AngleAdjust angleAdjust) {
        this.drivetrain = drivetrain;
        this.intakeLinear = intakeLinear;
        this.intakeRollers = intakeRollers;
        this.hopperFeeder = hopperFeeder;
        this.hopperFloor = hopperFloor;
        this.flywheel = flywheel;
        this.rotation = rotation;
        this.angleAdjust = angleAdjust;
    }
    @Log(groups = "components")
    public Pose3d getDrivetrainPose() {
        return new Pose3d(drivetrain.getPose());
    }
    @Log(groups = "components")
    public Pose3d getIntakePose() {
        return new Pose3d(Inches.of(11.407).minus(intakeLinear.getPosition()), Inches.zero(),
                Inches.of(10.667).minus(intakeLinear.getPosition().unaryMinus().times(Math.tan(11.9089 * Math.PI / 180.0))),
                new Rotation3d());
    }
    @Log(groups = "components")
    public Pose3d getTurretPose() {
        return new Pose3d(Inches.of(-5.25), Inches.of(7.0), Inches.of(13.0),
                new Rotation3d(Radians.zero(), Radians.zero(), rotation.getPosition()));
    }
    @Log(groups = "components")
    public Pose3d getAngleAdjustPose() {
        return getTurretPose().transformBy(new Transform3d(0.10936124320449, 0.0, 0.11448387412632,
                new Rotation3d(Radians.zero(), angleAdjust.getPosition(), Radians.zero())));
    }

}