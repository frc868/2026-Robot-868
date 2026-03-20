package frc.robot;

import static edu.wpi.first.units.Units.Inches;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.units.measure.Distance;
import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.Intake;

public class Constants {
    public static final double LOOP_TIME = 0.020; // 20 ms

    public static final class Controls {
        public static final int VIRPIL_DRIVER_PORT = 0;
        public static final int XBOX_MANUAL_PORT = 1;
        public static final int XBOX_TESTING_PORT = 5;

        public static final double JOYSTICK_INPUT_RATE_LIMIT = 3.0;
        public static final double JOYSTICK_INPUT_DEADBAND = 0.1;
        public static final double JOYSTICK_CURVE_EXP = 2.0;
        public static final double JOYSTICK_ROT_CURVE_EXP = 2.0;
        public static final double JOYSTICK_ROT_LIMIT = 0.8;
    }

    public static final class FieldConstants {
        public static final Pose3d RED_HUB_POSE = new Pose3d(Inches.of(469.11), Inches.of(158.84),
                Inches.of(72.0),
                new Rotation3d());
        public static final Pose3d BLUE_HUB_POSE = new Pose3d(Inches.of(182.11), Inches.of(158.84),
                Inches.of(72.0),
                new Rotation3d());

        public static final Pose3d LEFT_BLUE_PASSING_POSE = new Pose3d(Inches.of(72.5), Inches.of(62.3),
                Inches.zero(),
                new Rotation3d());
        public static final Pose3d RIGHT_BLUE_PASSING_POSE = new Pose3d(Inches.of(72.5), Inches.of(255.3),
                Inches.zero(), new Rotation3d());
        public static final Pose3d LEFT_RED_PASSING_POSE = new Pose3d(Inches.of(578.5), Inches.of(62.3),
                Inches.zero(),
                new Rotation3d());
        public static final Pose3d RIGHT_RED_PASSING_POSE = new Pose3d(Inches.of(578.5), Inches.of(255.3),
                Inches.zero(), new Rotation3d());

        public static final Distance FIELD_Y_CENTER = Inches.of(160.343750);

        public static final Pose2d INTAKE_FROM_RED_HP = new Pose2d(
                Inches.of(650.861280 - (Drivetrain.Constants.WHEEL_BASE.in(Inches) / 2.0)
                        - Intake.Constants.LINEAR.POSITION.EXTENDED.value.in(Inches) - 3.0),
                Inches.of(291.600507), new Rotation2d());
        public static final Pose2d INTAKE_FROM_BLUE_HP = new Pose2d(
                Inches.of(0.0 + (Drivetrain.Constants.WHEEL_BASE.in(Inches) / 2.0)
                        + Intake.Constants.LINEAR.POSITION.EXTENDED.value.in(Inches) + 3.0),
                Inches.of(26.100507), Rotation2d.kPi);

        public static final Pose2d RED_DRIVER_STATION_LINE = new Pose2d(
                Inches.of(650.597500 - Drivetrain.Constants.WHEEL_BASE.in(Inches) - 7.0),
                Inches.of(0.0), Rotation2d.kCW_Pi_2);
        public static final Pose2d BLUE_DRIVER_STATION_LINE = new Pose2d(
                Inches.of(Drivetrain.Constants.WHEEL_BASE.in(Inches) + 7.0), Inches.of(0.0),
                Rotation2d.kCCW_Pi_2);
    }
}