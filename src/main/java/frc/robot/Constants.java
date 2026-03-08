package frc.robot;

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
}