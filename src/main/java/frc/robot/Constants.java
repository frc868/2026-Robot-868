package frc.robot;

import static edu.wpi.first.units.Units.Inches;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;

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
        public static final Pose3d RED_HUB_POSE = new Pose3d(Inches.of(469.11), Inches.of(158.84), Inches.of(72.0),
                new Rotation3d());
        public static final Pose3d BLUE_HUB_POSE = new Pose3d(Inches.of(182.11), Inches.of(158.84), Inches.of(72.0),
                new Rotation3d());
    }
}