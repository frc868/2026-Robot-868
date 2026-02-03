package frc.robot;

public class Constants {
   public static final double LOOP_TIME = 0.020; //20 ms 

    public static final class Controls{

        //All variables are SUBJECT TO CHANGE
        public static final double JOYSTICK_INPUT_RATE_LIMIT = 3.0;
        public static final double JOYSTICK_INPUT_DEADBAND = 0.1;
        public static final double JOYSTICK_CURVE_EXP = 2.0;
        public static final double JOYSTICK_ROT_CURVE_EXP = 2.0;
        public static final double JOYSTICK_ROT_LIMIT = 0.8;
        public static final double AUTO_DRIVE_ADOPTIVE_SCALE_FACTOR = 0.5;
        
        public static final double MAX_ANGULAR_VELOCITY = 4.0;



    }
}
