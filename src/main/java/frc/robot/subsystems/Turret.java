package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.Turret.Constants.*;

import java.util.function.Supplier;

import com.ctre.phoenix6.controls.DynamicMotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.techhounds.houndutil.houndlib.subsystems.BasePivot;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.MomentOfInertia;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Turret.Constants.TURRET_POSITIONS;
import frc.robot.subsystems.Turret.Constants.TURRET_PROFILE_PARAMS;

@LoggedObject
public class Turret extends SubsystemBase implements BasePivot<TURRET_POSITIONS> {
    public static final class Constants {
        public static enum TURRET_POSITIONS {
            ZERO_POSITION(Radians.of(0)),
            FINAL_POSITION(Radians.of(0));

            public final Angle value;

            private TURRET_POSITIONS(Angle value) {
                this.value = value;
            }
        }

        public static enum TURRET_PROFILE_PARAMS {
            SLOW(0, 0, 0),
            MEDIUM(0, 0, 0),
            FAST(0, 0, 0);

            public final AngularVelocity speed;
            public final AngularAcceleration acceleration;
            public final double jerk;

            private TURRET_PROFILE_PARAMS(double speed, double acceleration, double jerk) {
                this.speed = RadiansPerSecond.of(speed);
                this.acceleration = RadiansPerSecondPerSecond.of(acceleration);
                this.jerk = jerk;
            }

        }

        public static final int TURRET_MOTOR_ID = 0; // Turret motor ID
        public static final Current TURRET_CURRENT_LIMIT = Amps.of(30); // Current limit for turret motor
        public static final InvertedValue TURRET_MOTOR_INVERTED = InvertedValue.CounterClockwise_Positive; // Motor
                                                                                                           // inversion

        public static final double MOTOR_TO_MECHANISM_RADIANS = 0; // Conversion factor from encoder rotations to
                                                                   // mechanism rotations

        public static final DCMotor GEAR_BOX = DCMotor.getKrakenX44(1);
        public static final MomentOfInertia MOMENT_OF_INERTIA = KilogramSquareMeters.of(0.0); // VERY ROUGH ESTIMATE
                                                                                              // of moment of inertia
                                                                                              // of the turret rotation
                                                                                              // mechanism
        public static Angle simPosition = Radians.of(0.0); // Simulation position

        public static final double kS = 0.0;// Feedforward gain for overcoming static friction
        public static final double kV = 0.0;// Feedforward gain for maintaining velocity
        public static final double kA = 0.0;// Feedforward gain for maintaining acceleration
        public static final double kP = 0.0;// Proportional gain for PID control
        public static final double kI = 0.0;// Integral gain for PID control
        public static final double kD = 0.0;// Derivative gain for PID control
        public static final AngularVelocity MAX_VELOCITY = RadiansPerSecond.of(0.0);// Maximum jerk for motion magic
        public static final AngularAcceleration MAX_ACCELERATION = RadiansPerSecondPerSecond.of(0.0);// Maximum
                                                                                                     // acceleration for
                                                                                                     // motion magic

        public static final Angle POSITION_TOLERANCE = Radians.of(0.1); // Tolerance for position control in Radians
    }

    @Log
    private final TalonFX turretMotor = new TalonFX(TURRET_MOTOR_ID);

    @Log
    private TURRET_PROFILE_PARAMS profileParams = TURRET_PROFILE_PARAMS.SLOW;

    @Log
    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true).withUseTimesync(true);

    @Log
    private final DynamicMotionMagicVoltage positionRequest = new DynamicMotionMagicVoltage(
        Radians.of(0),
        profileParams.speed,
        profileParams.acceleration);

    @Override public double getPosition() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'getPosition'");
    }

    @Override
    public void resetPosition() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'resetPosition'");
    }

    @Override
    public void setVoltage(double voltage) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'setVoltage'");
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'moveToCurrentGoalCommand'");
    }

    @Override
    public Command moveToPositionCommand(Supplier<TURRET_POSITIONS> goalPositionSupplier) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'moveToPositionCommand'");
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Double> goalPositionSupplier) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'moveToArbitraryPositionCommand'");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Double> delta) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'movePositionDeltaCommand'");
    }

    @Override
    public Command holdCurrentPositionCommand() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'holdCurrentPositionCommand'");
    }

    @Override
    public Command resetPositionCommand() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'resetPositionCommand'");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'setOverridenSpeedCommand'");
    }

    @Override
    public Command coastMotorsCommand() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'coastMotorsCommand'");
    }

}
