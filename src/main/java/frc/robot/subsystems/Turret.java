package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.Turret.Constants.*;

import java.util.function.Supplier;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DynamicMotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.techhounds.houndutil.houndlib.PositionTracker;
import com.techhounds.houndutil.houndlib.subsystems.BasePivot;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.MomentOfInertia;
import edu.wpi.first.units.measure.MutDistance;
import edu.wpi.first.units.measure.MutLinearVelocity;
import edu.wpi.first.units.measure.MutVoltage;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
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
            SLOW(0, 0),
            MEDIUM(0, 0),
            FAST(0, 0);

            public final AngularVelocity velocity;
            public final AngularAcceleration acceleration;

            private TURRET_PROFILE_PARAMS(double velocity, double acceleration) {
                this.velocity = RadiansPerSecond.of(velocity);
                this.acceleration = RadiansPerSecondPerSecond.of(acceleration);
            }
        }

        public static final int TURRET_MOTOR_ID = 0; // Turret motor ID
        public static final Current TURRET_CURRENT_LIMIT = Amps.of(30); // Current limit for turret motor
        public static final InvertedValue TURRET_MOTOR_INVERTED = InvertedValue.CounterClockwise_Positive; // Motor
                                                                                                           // inversion

        public static final double MOTOR_TO_MECHANISM_RATIO = 0; // Conversion factor from encoder rotations to
                                                                   // mechanism rotations

        public static final DCMotor GEAR_BOX = DCMotor.getKrakenX60Foc(1);
        public static final MomentOfInertia MOMENT_OF_INERTIA = KilogramSquareMeters.of(0.0); // VERY ROUGH ESTIMATE
                                                                                              // of moment of inertia
                                                                                              // of the turret rotation
                                                                                              // mechanism
        public static final Distance ARM_LENGTH = Meters.of(0.0);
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
    private final TalonFX turretMotor;

    private TURRET_PROFILE_PARAMS profileParams = TURRET_PROFILE_PARAMS.SLOW;

    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true).withUseTimesync(true);

    private final NeutralOut stopRequest = new NeutralOut().withUseTimesync(true);

    private final DynamicMotionMagicVoltage positionRequest = new DynamicMotionMagicVoltage(
            Radians.of(0),
            profileParams.velocity,
            profileParams.acceleration)
            .withEnableFOC(true)
            .withUseTimesync(true);

    private final StatusSignal<Angle> positionSignal;
    private final StatusSignal<AngularVelocity> velocitySignal;
    private final StatusSignal<AngularAcceleration> accelerationSignal;
    private final StatusSignal<Voltage> voltageSignal;

    @Log
    private boolean safetyTriggered = false;

    @Log
    private final SingleJointedArmSim turretSim = new SingleJointedArmSim(
            GEAR_BOX,
            MOTOR_TO_MECHANISM_RATIO,
            MOMENT_OF_INERTIA.in(KilogramSquareMeters),
            ARM_LENGTH.in(Meters),
            TURRET_POSITIONS.ZERO_POSITION.value.in(Radians),
            TURRET_POSITIONS.FINAL_POSITION.value.in(Radians),
            false,
            TURRET_POSITIONS.ZERO_POSITION.value.in(Radians));

    private final MutVoltage sysidAppliedVoltageMeasure = Volts.mutable(0);
    private final MutDistance sysidPositionMeasure = Meters.mutable(0);
    private final MutLinearVelocity sysidVelocityMeasure = MetersPerSecond.mutable(0);

    private final SysIdRoutine sysIdRoutine;

    private final PositionTracker positionTracker;
    private final MechanismLigament2d ligament;


    public Turret(){
        turretMotor = new TalonFX(TURRET_MOTOR_ID,"Canivore");
        TalonFXConfiguration turretConfig = new TalonFXConfiguration();
        turretConfig.MotorOutput
            .withInverted(TURRET_MOTOR_INVERTED)
            .withNeutralMode(NeutralModeValue.Brake);
        turretConfig.Feedback.withSensorToMechanismRatio(MOTOR_TO_MECHANISM_RATIO);

        if(RobotBase.isReal()){
            turretConfig.CurrentLimits
                .withStatorCurrentLimit(TURRET_CURRENT_LIMIT)
                .withStatorCurrentLimitEnable(true);
        }

        turretConfig.Slot0.kS = kS;
        turretConfig.Slot0.kV = kV;
        turretConfig.Slot0.kA = kA;
        turretConfig.Slot0.kP = kP;
        turretConfig.Slot0.kI = kI;
        turretConfig.Slot0.kD = kD;
        turretConfig.Slot0.StaticFeedforwardSign = StaticFeedforwardSignValue.UseVelocitySign;

        turretConfig.MotionMagic.MotionMagicCruiseVelocity = profileParams.velocity.in(RotationsPerSecond);
        turretConfig.MotionMagic.MotionMagicAcceleration = profileParams.acceleration.in(RotationsPerSecondPerSecond);

        turretMotor.getConfigurator().apply(turretConfig);
    }

    @Override
    public Angle getPosition() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'getPosition'");
    }

    @Override
    public void resetPosition() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'resetPosition'");
    }

    @Override
    public void setVoltage(Voltage voltage) {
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
    public Command moveToArbitraryPositionCommand(Supplier<Angle> goalPositionSupplier) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'moveToArbitraryPositionCommand'");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Angle> delta) {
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
    }}
