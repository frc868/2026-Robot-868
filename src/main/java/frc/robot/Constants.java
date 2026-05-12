package frc.robot;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.units.measure.Distance;

/** The unchanging global variables of the robot. */
public class Constants {
    /** Constants for how driver controls work. */
    public static final class Controls {
        /** The port the driver's joystick is on. */
        public static final int VIRPIL_DRIVER_PORT = 0;
        /** The port manual overrides are on. */
        public static final int XBOX_MANUAL_PORT = 1;
        /** The port testing controls are on. */
        public static final int XBOX_TESTING_PORT = 5;

        /** How significantly to limit the driver's change in input. */
        public static final double JOYSTICK_INPUT_RATE_LIMIT = 3.0;
        /** How much of a dead area to apply around joystick center. */
        public static final double JOYSTICK_INPUT_DEADBAND = 0.1;
        /** How significantly x and y joystick inputs are curved. */
        public static final double JOYSTICK_CURVE_EXP = 2.0;
        /** How significantly twist joystick inputs are curved. */
        public static final double JOYSTICK_ROT_CURVE_EXP = 2.0;
    }

    /** Constants of the physical field. */
    public static final class FieldConstants {
        /** The length (x-axis) of the field. */
        public static final Distance FIELD_LENGTH = Inches.of(651.22);
        /** The width (y-axis) of the field. */
        public static final Distance FIELD_WIDTH = Inches.of(317.69);

        /** The left-right (y-axis) center of the field. */
        public static final Distance FIELD_Y_CENTER = FIELD_WIDTH.div(2.0);

        /** The pose of the central funnel of the blue alliance hub. */
        public static final Pose3d BLUE_HUB_POSE = new Pose3d(Inches.of(182.11), FIELD_Y_CENTER, Inches.of(72.0),
                new Rotation3d());
        /** The pose of the central funnel of the red alliance hub. */
        public static final Pose3d RED_HUB_POSE = new Pose3d(Inches.of(469.11), FIELD_Y_CENTER, Inches.of(72.0),
                new Rotation3d());

        /** The pose of the passing location on the left side of the blue alliance. */
        public static final Pose3d LEFT_BLUE_PASSING_POSE = new Pose3d(Meters.of(1.68), Meters.of(2.57),
                Inches.zero(), new Rotation3d());
        /** The pose of the passing location on the right side of the blue alliance. */
        public static final Pose3d RIGHT_BLUE_PASSING_POSE = new Pose3d(Meters.of(1.68), Meters.of(5.499),
                Inches.zero(), new Rotation3d());
        /** The pose of the passing location on the left side of the red alliance. */
        public static final Pose3d LEFT_RED_PASSING_POSE = new Pose3d(Meters.of(14.86), Meters.of(2.57),
                Inches.zero(), new Rotation3d());
        /** The pose of the passing location on the right side of the red alliance. */
        public static final Pose3d RIGHT_RED_PASSING_POSE = new Pose3d(Meters.of(14.86), Meters.of(5.499),
                Inches.zero(), new Rotation3d());

        /**
         * The pose for the drivetrain to reach in order to intake from the blue
         * alliance Outpose
         */
        public static final Pose2d INTAKE_FROM_BLUE_HP = new Pose2d(Inches.of(26.0), Inches.of(26.100507),
                Rotation2d.kPi);
        /**
         * The pose for the drivetrain to reach in order to intake from the red alliance
         * Outpose
         */
        public static final Pose2d INTAKE_FROM_RED_HP = new Pose2d(Inches.of(650.861280 - 26.0), Inches.of(291.600507),
                new Rotation2d());

        /**
         * The line in front of and parallel to the blue driver station wall along which
         * we can drive to pickup Fuel
         */
        public static final Pose2d BLUE_DRIVER_STATION_LINE = new Pose2d(Inches.of(19.0), Inches.zero(),
                Rotation2d.kCCW_Pi_2);
        /**
         * The line in front of and parallel to the red driver station wall along which
         * we can drive to pickup Fuel
         */
        public static final Pose2d RED_DRIVER_STATION_LINE = new Pose2d(Inches.of(650.597500 - 19.0), Inches.zero(),
                Rotation2d.kCW_Pi_2);
    }
}