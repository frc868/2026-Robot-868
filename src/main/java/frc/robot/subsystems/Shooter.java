package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.Shooter.Constants.*;

import java.util.function.Supplier;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.HoundConstants;
import com.techhounds.houndutil.houndlib.subsystems.BaseFlywheel;
import com.techhounds.houndutil.houndlog.SignalManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;
import com.techhounds.houndutil.houndlog.loggers.TunableDouble;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.interpolation.InterpolatingTreeMap;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

/** The flywheel shooter of the robot. */
@LoggedObject
public class Shooter extends SubsystemBase implements BaseFlywheel {
    /** The unchanging variables of this mechanism. */
    public static final class Constants {
        /** The CAN ID of the left motor. */
        public static final int CAN_ID_LEFT = 15;
        /** The CAN ID of the right motor. */
        public static final int CAN_ID_RIGHT = 17;
        /** THe CAN bus the motors are on. */
        public static final String CAN_BUS = "canivore";

        /** The current limit of the motors. */
        public static final Current CURRENT_LIMIT = Amps.of(80);

        /** The gear ratio between the motor and the flywheel. */
        public static final double GEAR_RATIO = 17.0 / 12.0;
        /** The direction the motor should spin with positive voltage. */
        public static final InvertedValue INVERSION = InvertedValue.CounterClockwise_Positive;

        /** The S gain for the flywheel spinning. */
        public static final double kS = RobotBase.isReal() ? 0.15 : 0.02;
        /** The V gain for the flywheel spinning. */
        public static final double kV = RobotBase.isReal() ? 0.18 : 0.115;
        /** The A gain for the flywheel spinning. */
        public static final double kA = RobotBase.isReal() ? 0.01 : 0.004;

        /** The P gain for the flywheel spinning. */
        public static final double kP = RobotBase.isReal() ? 0.75 : 0.18;
        /** The I gain for the flywheel spinning. */
        public static final double kI = RobotBase.isReal() ? 0.0 : 0.0;
        /** The D gain for the flywheel spinning. */
        public static final double kD = RobotBase.isReal() ? 0.01 : 0.0025;

        /** The acceptable velocity from the goal velocity. */
        public static final AngularVelocity TOLERANCE = RPM.of(500.0);

        /** The moment of inertia of the flywheel. */
        public static final MomentOfInertia MOMENT_OF_INERTIA = KilogramSquareMeters.of(0.0008);
        /** A representation of the motor's gearbox. */
        public static final DCMotor MOTOR_GEARBOX_REPR = DCMotor.getKrakenX60Foc(2);

        /** The speed for the shooter to idle at when not in use. */
        public static final AngularVelocity IDLE_VELOCITY = RPM.of(1600.0);

        /**
         * The look up table for the flywheel speed at a given distance from the hub.
         */
        public static final InterpolatingTreeMap<Distance, AngularVelocity> HUB_DISTANCE_TO_SHOT_SPEED = new InterpolatingTreeMap<>(
                (a, b, query) -> MathUtil.inverseInterpolate(a.in(Meters), b.in(Meters), query.in(Meters)),
                (a, b, t) -> RadiansPerSecond
                        .of(MathUtil.interpolate(a.in(RadiansPerSecond), b.in(RadiansPerSecond), t)));
        static {
            // Tested
            HUB_DISTANCE_TO_SHOT_SPEED.put(Feet.of(5.0), RPM.of(2000.0));
            HUB_DISTANCE_TO_SHOT_SPEED.put(Feet.of(6.3), RPM.of(2100.0));
            HUB_DISTANCE_TO_SHOT_SPEED.put(Feet.of(7.1), RPM.of(2200.0));
            HUB_DISTANCE_TO_SHOT_SPEED.put(Feet.of(8.2), RPM.of(2300.0));
            HUB_DISTANCE_TO_SHOT_SPEED.put(Feet.of(9.3), RPM.of(2450.0 - 65.0));
            HUB_DISTANCE_TO_SHOT_SPEED.put(Feet.of(10.4), RPM.of(2450.0 - 50.0));
            HUB_DISTANCE_TO_SHOT_SPEED.put(Feet.of(11.25), RPM.of(2450.0 - 50.0));
            HUB_DISTANCE_TO_SHOT_SPEED.put(Feet.of(12.3), RPM.of(2450.0 - 25.0));
            HUB_DISTANCE_TO_SHOT_SPEED.put(Feet.of(13.7), RPM.of(2500.0 - 25.0));
            HUB_DISTANCE_TO_SHOT_SPEED.put(Feet.of(14.7), RPM.of(2625.0 - 50.0));
            HUB_DISTANCE_TO_SHOT_SPEED.put(Feet.of(15.8), RPM.of(2725.0 - 25.0));
            HUB_DISTANCE_TO_SHOT_SPEED.put(Feet.of(16.75), RPM.of(2800.0 - 25.0));
            HUB_DISTANCE_TO_SHOT_SPEED.put(Feet.of(17.45), RPM.of(2800.0 - 50.0));
            // Theoretical
            HUB_DISTANCE_TO_SHOT_SPEED.put(Feet.of(19.0), RPM.of(2900.0 - 25.0));
            HUB_DISTANCE_TO_SHOT_SPEED.put(Feet.of(20.0), RPM.of(2975.0 - 25.0));
            HUB_DISTANCE_TO_SHOT_SPEED.put(Feet.of(22.0), RPM.of(3075.0 - 25.0));
            HUB_DISTANCE_TO_SHOT_SPEED.put(Feet.of(24.0), RPM.of(3200.0 - 25.0));
            HUB_DISTANCE_TO_SHOT_SPEED.put(Feet.of(26.0), RPM.of(3300.0 - 25.0));
            HUB_DISTANCE_TO_SHOT_SPEED.put(Feet.of(28.0), RPM.of(3425.0 - 25.0));
            HUB_DISTANCE_TO_SHOT_SPEED.put(Feet.of(30.0), RPM.of(3550.0 - 25.0));
        }

        /**
         * The look up table for the flywheel speed at a given distance from the
         * targeted passing location
         */
        public static final InterpolatingTreeMap<Distance, AngularVelocity> PASSING_DISTANCE_TO_SHOT_SPEED = new InterpolatingTreeMap<>(
                (a, b, query) -> MathUtil.inverseInterpolate(a.in(Meters), b.in(Meters), query.in(Meters)),
                (a, b, t) -> RadiansPerSecond
                        .of(MathUtil.interpolate(a.in(RadiansPerSecond), b.in(RadiansPerSecond), t)));
        static {
            // Tested
            PASSING_DISTANCE_TO_SHOT_SPEED.put(Feet.of(12.0), RPM.of(1950.0));
            PASSING_DISTANCE_TO_SHOT_SPEED.put(Feet.of(14.2), RPM.of(2050.0));
            PASSING_DISTANCE_TO_SHOT_SPEED.put(Feet.of(16.1), RPM.of(2250.0));
            PASSING_DISTANCE_TO_SHOT_SPEED.put(Feet.of(18.1), RPM.of(2450.0));
            PASSING_DISTANCE_TO_SHOT_SPEED.put(Feet.of(20.5), RPM.of(2775.0));
            PASSING_DISTANCE_TO_SHOT_SPEED.put(Feet.of(22.6), RPM.of(2875.0));
            PASSING_DISTANCE_TO_SHOT_SPEED.put(Feet.of(24.7), RPM.of(3000.0));
            PASSING_DISTANCE_TO_SHOT_SPEED.put(Feet.of(26.7), RPM.of(3200.0));
            PASSING_DISTANCE_TO_SHOT_SPEED.put(Feet.of(28.5), RPM.of(3350.0));
            PASSING_DISTANCE_TO_SHOT_SPEED.put(Feet.of(32.0), RPM.of(3675.0));
            PASSING_DISTANCE_TO_SHOT_SPEED.put(Feet.of(35.5), RPM.of(3950.0));

            PASSING_DISTANCE_TO_SHOT_SPEED.put(Feet.of(36.0), RPM.of(2800.0));
            PASSING_DISTANCE_TO_SHOT_SPEED.put(Feet.of(37.0), RPM.of(2800.0));
            PASSING_DISTANCE_TO_SHOT_SPEED.put(Feet.of(39.4), RPM.of(3000.0));
            PASSING_DISTANCE_TO_SHOT_SPEED.put(Feet.of(50.0), RPM.of(3600.0));
        }
    }

    /** A tunable used to test velocities without redeploying. */
    public static TunableDouble shooterTestingVelocityRPM = new TunableDouble("shooterTestingVelocityRPM",
            IDLE_VELOCITY.in(RPM));

    /** The left motor that drives the flywheel. */
    @Log
    private TalonFX leftMotor;
    /** The right motor that drives the flywheel. */
    @Log
    private TalonFX rightMotor;

    /** The velocity for the flywheel to target. */
    @Log
    public AngularVelocity goalVelocity = IDLE_VELOCITY;

    /** The controller to request a velocity. */
    @Log
    private final MotionMagicVelocityVoltage velocityRequest = new MotionMagicVelocityVoltage(goalVelocity)
            .withEnableFOC(true).withUseTimesync(true);
    /** The controller to set a voltage. */
    @Log
    private final VoltageOut voltageRequest = new VoltageOut(0.0).withEnableFOC(true).withUseTimesync(true);

    /** A signal containing the velocity of the flywheel. */
    private final StatusSignal<AngularVelocity> velocitySignal;
    /** A signal containing the acceleration of the flywheel. */
    private final StatusSignal<AngularAcceleration> accelerationSignal;
    /** A signal containing the applied voltage of the flywheel. */
    private final StatusSignal<Voltage> voltageSignal;

    /** The System Identification (SysId) routine of the flywheel. */
    private final SysIdRoutine sysIdRoutine;
    /** The mutable voltage used when running a SysId routine. */
    private final MutVoltage sysIdAppliedVoltageMeasure = Volts.mutable(0);
    /** The mutable position used when running a SysId routine. */
    private final MutAngle sysIdPositionMeasure = Rotations.mutable(0);
    /** The mutable velocity used when running a SysId routine. */
    private final MutAngularVelocity sysIdVelocityMeasure = RotationsPerSecond.mutable(0);

    /** The simulation representation of the flywheel. */
    private FlywheelSim sim = new FlywheelSim(
            LinearSystemId.createFlywheelSystem(
                    MOTOR_GEARBOX_REPR,
                    MOMENT_OF_INERTIA.in(KilogramSquareMeters),
                    GEAR_RATIO),
            MOTOR_GEARBOX_REPR);

    /** Whether the shooter has reached its goal velocity. */
    public final Trigger isAtGoal;

    /** Initialize the flywheel. */
    public Shooter() {
        leftMotor = new TalonFX(CAN_ID_LEFT, CAN_BUS);
        rightMotor = new TalonFX(CAN_ID_RIGHT, CAN_BUS);
        TalonFXConfiguration motorsConfig = new TalonFXConfiguration();

        if (RobotBase.isReal()) {
            motorsConfig.CurrentLimits
                    .withStatorCurrentLimit(CURRENT_LIMIT)
                    .withStatorCurrentLimitEnable(true);
        }
        motorsConfig.Feedback.withSensorToMechanismRatio(GEAR_RATIO);
        motorsConfig.MotorOutput
                .withInverted(INVERSION)
                .withNeutralMode(NeutralModeValue.Coast);
        motorsConfig.Slot0.withKS(kS).withKV(kV).withKA(kA).withKP(kP).withKI(kI).withKD(kD);
        motorsConfig.MotionMagic // for some reason it won't work without this
                .withMotionMagicAcceleration(9999)
                .withMotionMagicJerk(9999);

        leftMotor.getConfigurator().apply(motorsConfig);
        rightMotor.getConfigurator().apply(motorsConfig);

        rightMotor.setControl(new Follower(CAN_ID_LEFT, MotorAlignmentValue.Opposed));

        velocitySignal = leftMotor.getVelocity();
        accelerationSignal = leftMotor.getAcceleration();
        voltageSignal = leftMotor.getMotorVoltage();

        SignalManager.register(CAN_BUS, velocitySignal, accelerationSignal, voltageSignal);

        sysIdRoutine = new SysIdRoutine(
                new SysIdRoutine.Config(Volts.of(1).per(Second), Volts.of(7), Seconds.of(10),
                        (state) -> SignalLogger.writeString("state", state.toString())),
                new SysIdRoutine.Mechanism(
                        (Voltage volts) -> setVoltage(volts),
                        log -> {
                            log.motor("shooter_motors")
                                    .voltage(sysIdAppliedVoltageMeasure.mut_replace(voltageSignal.getValueAsDouble(),
                                            Volts))
                                    .angularPosition(sysIdPositionMeasure.mut_replace(
                                            leftMotor.getPosition().getValue().in(Rotations),
                                            Rotations))
                                    .angularVelocity(sysIdVelocityMeasure.mut_replace(velocitySignal.getValueAsDouble(),
                                            RotationsPerSecond));
                        },
                        this));

        isAtGoal = new Trigger(() -> atGoal());

        setDefaultCommand(spinAtVelocityCommand(() -> IDLE_VELOCITY));
    }

    /** Update simulation specific stuff. */
    @Override
    public void simulationPeriodic() {
        // set the input (the voltage of the motor)
        sim.setInputVoltage(leftMotor.getMotorVoltage().getValueAsDouble());
        // update the sim
        sim.update(HoundConstants.LOOP_TIME.in(Seconds));

        leftMotor.getSimState().setRotorVelocity(sim.getAngularVelocity().times(GEAR_RATIO));
        rightMotor.getSimState().setRotorVelocity(sim.getAngularVelocity().times(GEAR_RATIO));

        leftMotor.getSimState().setRotorAcceleration(sim.getAngularAcceleration().div(GEAR_RATIO));
        rightMotor.getSimState().setRotorAcceleration(sim.getAngularAcceleration().div(GEAR_RATIO));
    }

    @Log
    @Override
    public AngularVelocity getVelocity() {
        return velocitySignal.getValue();
    }

    @Override
    public void setVoltage(Voltage voltage) {
        leftMotor.setControl(voltageRequest.withOutput(MathUtil.clamp(voltage.in(Volts), -12, 12)));
    }

    @Override
    public Command spinAtVelocityCommand(Supplier<AngularVelocity> goalVelocitySupplier) {
        return runEnd(() -> {
            goalVelocity = goalVelocitySupplier.get();
            leftMotor.setControl(velocityRequest.withVelocity(goalVelocity));
        }, () -> leftMotor.stopMotor()).withName("shooter.spinAtVelocity");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(() -> setVoltage(Volts.of(speed.get() * 12.0)),
                () -> leftMotor.stopMotor()).withName("shooter.setOverridenSpeed");
    }

    @Override
    public Command coastMotorsCommand() {
        return startEnd(() -> {
            leftMotor.stopMotor();
            leftMotor.setNeutralMode(NeutralModeValue.Coast);
            rightMotor.stopMotor();
            rightMotor.setNeutralMode(NeutralModeValue.Coast);
        }, () -> {
            leftMotor.setNeutralMode(NeutralModeValue.Brake);
            rightMotor.setNeutralMode(NeutralModeValue.Brake);

            goalVelocity = getVelocity();
        }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming).withName("shooter.coastMotors");
    }

    /**
     * Creates a command that has the flywheel spin up to target the hub from a
     * given distance.
     * 
     * @param distanceSupplier a supplier of the distance
     * @return the command
     */
    public Command targetHubCommand(Supplier<Distance> distanceSupplier) {
        return spinAtVelocityCommand(() -> HUB_DISTANCE_TO_SHOT_SPEED.get(distanceSupplier.get()))
                .withName("shooter.targetHub");
    }

    /**
     * Creates a command that has the flywheel spin up to target passing from a
     * given distance.
     * 
     * @param distanceSupplier a supplier of the distance
     * @return the command
     */
    public Command targetPassingCommand(Supplier<Distance> distanceSupplier) {
        return spinAtVelocityCommand(() -> PASSING_DISTANCE_TO_SHOT_SPEED.get(distanceSupplier.get()))
                .withName("shooter.targetPassing");
    }

    /**
     * A command to run the WPILib System Identification routine quasistatically in
     * the desired direction.
     * 
     * @param direction the desired direction
     * @return the command
     */
    public Command sysIdQuasistaticCommand(SysIdRoutine.Direction direction) {
        return sysIdRoutine.quasistatic(direction).withName("shooter.sysIdQuasistatic");
    }

    /**
     * A command to run the WPILib System Identification routine dynamically in the
     * desired direction.
     * 
     * @param direction the desired direction
     * @return the command
     */
    public Command sysIdDynamicCommand(SysIdRoutine.Direction direction) {
        return sysIdRoutine.dynamic(direction).withName("shooter.sysIdDynamic");
    }

    /**
     * Get whether the shooter is at its target velocity.
     * 
     * @return true if yes, false otherwise
     */
    @Log
    public boolean atGoal() {
        return getVelocity().isNear(goalVelocity, TOLERANCE);
    }
}