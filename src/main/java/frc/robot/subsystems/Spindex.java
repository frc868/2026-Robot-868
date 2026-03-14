package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.Spindex.Constants.*;

import java.util.function.Supplier;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.EqualsUtil;
import com.techhounds.houndutil.houndlib.subsystems.BaseFlywheel;
import com.techhounds.houndutil.houndlog.SignalManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.AngularAccelerationUnit;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.MomentOfInertia;
import edu.wpi.first.units.measure.MutAngle;
import edu.wpi.first.units.measure.MutAngularVelocity;
import edu.wpi.first.units.measure.MutVoltage;
import edu.wpi.first.units.measure.Velocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

/** The flywheel spindexer of the robot */
@LoggedObject
public class Spindex extends SubsystemBase implements BaseFlywheel {
    /** The unchanging variables of this mechanism */
    public static final class Constants {
        /** The CAN ID of the motor */
        public static final int CAN_ID = 7;
        /** THe CAN bus the motor is on */
        public static final String CAN_BUS = "canivore";

        /** The direction the motor should spin with positive voltage */
        public static final InvertedValue INVERSION = InvertedValue.Clockwise_Positive;
        /** The gear ratio between the motor and the flywheel */
        public static final double GEAR_RATIO = 12.0 / 1.0;

        /** The current limit of the motors */
        public static final Current CURRENT_LIMIT = Amps.of(40);

        /** A representation of the motor's gearbox */
        public static final DCMotor MOTOR_GEARBOX_REPR = DCMotor.getKrakenX60Foc(1);
        /** The moment of inertia of the flywheel */
        public static final MomentOfInertia MOMENT_OF_INERTIA = KilogramSquareMeters.of(0.0008);

        /** The S gain for the flywheel spinning */
        public static final double kS = RobotBase.isReal() ? 0.36914 : 0.8;
        /** The V gain for the flywheel spinning */
        public static final double kV = RobotBase.isReal() ? 1.474 : 0.115;
        /** The A gain for the flywheel spinning */
        public static final double kA = RobotBase.isReal() ? 0.064689 : 0.004;

        /** The P gain for the flywheel spinning */
        public static final double kP = RobotBase.isReal() ? 1.2603 : 5.0;
        /** The I gain for the flywheel spinning */
        public static final double kI = RobotBase.isReal() ? 0.0 : 0.0;
        /** The D gain for the flywheel spinning */
        public static final double kD = RobotBase.isReal() ? 0.0 : 0.0025;

        /** The acceleration for motion profiling */
        public static final AngularAcceleration MAX_ACCELERATION = RadiansPerSecondPerSecond.of(300);
        /** The jerk for motion profiling */
        public static final Velocity<AngularAccelerationUnit> MAX_JERK = RadiansPerSecondPerSecond.per(Second).of(12);

        /** The acceptable velocity from the goal velocity */
        public static final AngularVelocity TOLERANCE = DegreesPerSecond.of(3);

        /** The velocity the spindex will idle at */
        public static final AngularVelocity IDLE_VELOCITY = RotationsPerSecond.of(0.5);
        /** The velocity the spindex will move at most of the time */
        public static final AngularVelocity SHOOT_VELOCITY = RotationsPerSecond.of(2.0);
    }

    /** The motor that drives the flywheel */
    @Log
    private final TalonFX motor;

    /** The controller to request a velocity */
    private final MotionMagicVelocityVoltage velocityRequest = new MotionMagicVelocityVoltage(0).withEnableFOC(true)
            .withUseTimesync(true);
    /** The controller to set a voltage */
    private final VoltageOut voltageRequest = new VoltageOut(0.0).withEnableFOC(true).withUseTimesync(true);

    /** A signal containing the velocity of the flywheel */
    private final StatusSignal<AngularVelocity> velocitySignal;
    /** A signal containing the acceleration of the flywheel */
    private final StatusSignal<AngularAcceleration> accelerationSignal;
    /** A signal containing the applied voltage of the flywheel */
    private final StatusSignal<Voltage> voltageSignal;

    /** The velocity for the flywheel to target */
    @Log
    private AngularVelocity goalVelocity = RadiansPerSecond.of(0);

    private Angle position = Radians.zero();

    /** The simulation representation of the flywheel */
    private FlywheelSim sim = new FlywheelSim(
            LinearSystemId.createFlywheelSystem(
                    MOTOR_GEARBOX_REPR,
                    MOMENT_OF_INERTIA.in(KilogramSquareMeters),
                    GEAR_RATIO),
            MOTOR_GEARBOX_REPR);

    /** The System Identification (SysId) routine of the flywheel */
    private final SysIdRoutine sysIdRoutine;
    /** The mutable voltage used when running a SysId routine */
    private final MutVoltage sysIdAppliedVoltageMeasure = Volts.mutable(0);
    /** The mutable position used when running a SysId routine */
    private final MutAngle sysIdPositionMeasure = Rotations.mutable(0);
    /** The mutable velocity used when running a SysId routine */
    private final MutAngularVelocity sysIdVelocityMeasure = RotationsPerSecond.mutable(0);

    /** Initialize the flywheel */
    public Spindex() {
        motor = new TalonFX(CAN_ID, CAN_BUS);
        TalonFXConfiguration motorConfig = new TalonFXConfiguration();

        if (RobotBase.isReal()) {
            motorConfig.CurrentLimits
                    .withStatorCurrentLimit(CURRENT_LIMIT)
                    .withStatorCurrentLimitEnable(true);
        }

        motorConfig.MotorOutput.withInverted(INVERSION);

        motorConfig.Feedback.withSensorToMechanismRatio(GEAR_RATIO);

        motorConfig.Slot0.withKP(kP).withKI(kI).withKD(kD).withKS(kS).withKV(kV).withKA(kA);

        motorConfig.MotionMagic
                .withMotionMagicAcceleration(MAX_ACCELERATION)
                .withMotionMagicJerk(MAX_JERK);

        motor.getConfigurator().apply(motorConfig);

        velocitySignal = motor.getVelocity();
        accelerationSignal = motor.getAcceleration();
        voltageSignal = motor.getMotorVoltage();

        SignalManager.register(CAN_BUS, velocitySignal, accelerationSignal, voltageSignal);

        sysIdRoutine = new SysIdRoutine(
                new SysIdRoutine.Config(Volts.of(1).per(Second), Volts.of(7), Seconds.of(10),
                        (state) -> SignalLogger.writeString("state", state.toString())),
                new SysIdRoutine.Mechanism(
                        (Voltage volts) -> setVoltage(volts),
                        log -> {
                            log.motor("spindex_motor")
                                    .voltage(sysIdAppliedVoltageMeasure.mut_replace(voltageSignal.getValueAsDouble(),
                                            Volts))
                                    .angularPosition(sysIdPositionMeasure.mut_replace(
                                            motor.getPosition().getValue().in(Rotations),
                                            Rotations))
                                    .angularVelocity(sysIdVelocityMeasure.mut_replace(velocitySignal.getValueAsDouble(),
                                            RotationsPerSecond));
                        },
                        this));
    }

    /** Update simulation specific stuff */
    @Override
    public void simulationPeriodic() {
        // set the input (the voltage of the motor)
        sim.setInputVoltage(motor.getMotorVoltage().getValueAsDouble());
        // update the sim
        sim.update(0.020);

        position = Radians.of(position.in(Radians) + sim.getAngularVelocityRadPerSec() * .02);

        motor.getSimState().setRawRotorPosition(position.div(GEAR_RATIO));
        motor.getSimState().setRotorVelocity(sim.getAngularVelocity().div(GEAR_RATIO));

        motor.getSimState().setRotorAcceleration(sim.getAngularAcceleration().div(GEAR_RATIO));
    }

    @Log
    @Override
    public AngularVelocity getVelocity() {
        return velocitySignal.getValue();
    }

    @Override
    public void setVoltage(Voltage voltage) {
        motor.setControl(voltageRequest.withOutput(MathUtil.clamp(voltage.in(Volts), -12, 12)));
    }

    @Override
    public Command spinAtVelocityCommand(Supplier<AngularVelocity> goalVelocitySupplier) {
        return runEnd(() -> {
            goalVelocity = goalVelocitySupplier.get();
            motor.setControl(velocityRequest.withVelocity(goalVelocity));
        }, () -> motor.stopMotor());
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(() -> setVoltage(Volts.of(speed.get() * 12.0)), () -> motor.stopMotor());
    }

    @Override
    public Command coastMotorsCommand() {
        return runEnd(() -> {
            motor.stopMotor();
            motor.setNeutralMode(NeutralModeValue.Coast);
        }, () -> {
            motor.setNeutralMode(NeutralModeValue.Brake);

            goalVelocity = getVelocity();
        }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming).withName("shooter.coastMotors");
    }

    /**
     * Creates a command that runs the spindexer backward a half rotation before
     * running forward to prevent fuel from getting stuck
     * 
     * @return the command
     */
    public Command runCommand() {
        return Commands.sequence(
                setOverridenSpeedCommand(() -> .5).withTimeout(.5),
                setOverridenSpeedCommand(() -> 0.6))
                // spindex.spinAtVelocityCommand(() ->
                // RotationsPerSecond.of(1.0)).withTimeout(.5).asProxy(),
                // spindex.spinAtVelocityCommand(() -> RotationsPerSecond.of(2.0)).asProxy())
                .withName("spindex.run");
    }

    /**
     * A command to run the WPILib System Identification routine quasistatically in
     * the desired direction
     * 
     * @param direction the desired direction
     * @return the command
     */
    public Command sysIdQuasistaticCommand(SysIdRoutine.Direction direction) {
        return sysIdRoutine.quasistatic(direction).withName("shooter.sysIdQuasistatic");
    }

    /**
     * A command to run the WPILib System Identification routine dynamically in the
     * desired direction
     * 
     * @param direction the desired direction
     * @return the command
     */
    public Command sysIdDynamicCommand(SysIdRoutine.Direction direction) {
        return sysIdRoutine.dynamic(direction).withName("shooter.sysIdDynamic");
    }

    /**
     * A method to return whether the spindex is at its target velocity
     * 
     * @return true if yes, false otherwise
     */
    @Log
    public boolean atGoal() {
        return EqualsUtil.epsilonEquals(getVelocity(), goalVelocity, TOLERANCE);
    }

    /**
     * Get the pose of the spindexer
     * 
     * @return the pose
     */
    @Log(groups = "components")
    public Pose3d getComponentPose() {
        return new Pose3d(0.03625566865973, 0.01565339673307, 0.1333514,
                new Rotation3d(Radians.zero(), Radians.zero(), position));
    }
}