package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.Intake.Constants.*;

import java.util.function.Supplier;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DynamicMotionMagicVoltage;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.Utils;
import com.techhounds.houndutil.houndlib.subsystems.BaseIntake;
import com.techhounds.houndutil.houndlib.subsystems.BaseLinearMechanism;
import com.techhounds.houndutil.houndlog.SignalManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N2;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.LinearSystemSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

/** The linearly extending intake of the robot */
@LoggedObject
public class Intake extends SubsystemBase implements BaseIntake, BaseLinearMechanism<LINEAR.POSITION> {
    /** The unchanging variables of this mechanism */
    public static final class Constants {
        /** The variables for the linear extension of the intake */
        public static final class LINEAR {
            /** The HORIZONTAL set positions the intake */
            public static enum POSITION {
                EXTENDED(Inches.of(11.47)),
                ZERO(Inches.of(0.0)), // Slightly inside frame perimeter
                STOW(Inches.of(3.2)),
                MIN(ZERO.value),
                MAX(EXTENDED.value),
                SHUFFLE(Inches.of(6.0));

                public final Distance value;

                private POSITION(Distance value) {
                    this.value = value;
                }
            }

            /** The CAN ID of the left linear motor */
            public static final int CAN_ID_LEFT = 2;
            /** The CAN ID of the right linear motor */
            public static final int CAN_ID_RIGHT = 7;
            /** The CAN bus of the linear motors */
            public static final String CAN_BUS = "canivore";

            /** The current limit of the linear motors */
            public static final Current CURRENT_LIMIT = Amps.of(60); // left_cur

            /** The gear ratio between the linear motors and the pinion */
            public static final double GEAR_RATIO = 48.0 / 11.0;
            /** The direction the left linear motor should spin with positive voltage */
            public static final InvertedValue LEFT_INVERSION = InvertedValue.CounterClockwise_Positive;
            /** The direction the right linear motor should spin with positive voltage */
            public static final InvertedValue RIGHT_INVERSION = InvertedValue.Clockwise_Positive;

            /** The S gain for the intake extension */
            public static final double kS = RobotBase.isReal() ? 0.20 : 0.22;
            /** The V gain for the intake extension */
            public static final double kV = RobotBase.isReal() ? 0.15 : 1.25;
            /** The G gain for the intake extension */
            public static final double kG = RobotBase.isReal() ? 0.03 : 0.05;
            /** The A gain for the intake extension */
            public static final double kA = RobotBase.isReal() ? 0.02 : 0.1;

            /** The P gain for the intake extension */
            public static final double kP = RobotBase.isReal() ? 8.0 : 22.0; // 8.0
            /** The I gain for the intake extension */
            public static final double kI = RobotBase.isReal() ? 0.0 : 0.0; // 0.0
            /** The D gain for the intake extension */
            public static final double kD = RobotBase.isReal() ? 0.2 : 0.6; // 0.2

            /** The acceptable linear distance from the goal position */
            public static final Distance TOLERANCE = Inches.of(1.0);
            /** The linear cruise velocity for motion profiling */
            public static final LinearVelocity MAX_VELOCITY = FeetPerSecond.of(5.0); // was 2.5
            /** The linear acceleration for motion profiling */
            public static final LinearAcceleration MAX_ACCELERATION = FeetPerSecondPerSecond.of(5.0);

            /** The diameter of the pinion gear where the teeth mesh ('pitch diameter') */
            public static final Distance PINION_PITCH_DIAMETER = Inches.of(.9);
            /** The circumference of the pinion gear where the teeth mesh */
            public static final Distance PINION_PITCH_CIRCUMFERENCE = PINION_PITCH_DIAMETER.times(Math.PI);
            /** The angle of the rack relative to horizontal */
            public static final Angle RACK_ANGLE = Degrees.of(11.47);
            /** The combined mass of the moving parts */
            public static final Mass MASS = Pounds.of(10.599);
            /** A representation of the linear motors' gearbox */
            public static final DCMotor MOTOR_GEARBOX_REPR = DCMotor.getKrakenX44(2);
        }

        /** The variables for the rollers for fuel intaking */
        public static final class ROLLER {
            /** The CAN ID of the left roller motor */
            public static final int CAN_ID_LEFT = 9;
            /** The CAN ID of the right roller motor */
            public static final int CAN_ID_RIGHT = 8;
            /** The CAN bus of the roller motors */
            public static final String CAN_BUS = "rio";

            /** The current limit of the roller motors */
            public static final Current CURRENT_LIMIT = Amps.of(40);

            /** The direction the roller motors should spin with positive voltage */
            public static final InvertedValue INVERSION = InvertedValue.CounterClockwise_Positive;

            /** The voltage used to index a fuel into the robot */
            public static final Voltage FORWARD_VOLTAGE = Volts.of(12.0); // 8.0
            /** The voltage used to eject a fuel from the robot */
            public static final Voltage REVERSE_VOLTAGE = Volts.of(-8.0);
        }
    }

    /** The motor that drives the roller on the left */
    @Log
    private final TalonFX leftRollerMotor;
    /** The motor that drives the roller on the right */
    @Log
    private final TalonFX rightRollerMotor;
    /** The motor that drives the linear extension on the left */
    @Log
    private final TalonFX leftLinearMotor;
    /** The motor that drives the linear extension on the right */
    @Log
    private final TalonFX rightLinearMotor;

    /** The position for the intake to target */
    @Log
    private Distance goalPosition = LINEAR.POSITION.ZERO.value;

    /** The controller to request a position */
    private final DynamicMotionMagicVoltage positionRequest = new DynamicMotionMagicVoltage(
            Rotations.of(goalPosition.in(Meters) / LINEAR.PINION_PITCH_CIRCUMFERENCE.in(Meters)),
            RotationsPerSecond
                    .of(LINEAR.MAX_VELOCITY.in(MetersPerSecond) / LINEAR.PINION_PITCH_CIRCUMFERENCE.in(Meters)),
            RotationsPerSecondPerSecond.of(LINEAR.MAX_ACCELERATION.in(MetersPerSecondPerSecond)
                    / LINEAR.PINION_PITCH_CIRCUMFERENCE.in(Meters)))
            .withEnableFOC(true).withUseTimesync(true);
    /** The controller to set a roller voltage */
    private final VoltageOut linearVoltageRequest = new VoltageOut(0).withEnableFOC(true).withUseTimesync(true);
    /** The controller to set a roller voltage */
    private final VoltageOut rollerVoltageRequest = new VoltageOut(0).withEnableFOC(true).withUseTimesync(true);

    /** A signal containing the angle of the intake pinions */
    private final StatusSignal<Angle> positionLinearSignal;
    /** A signal containing the velocity of the intake pinions */
    private final StatusSignal<AngularVelocity> velocityLinearSignal;
    /** A signal containing the acceleration of the intake pinions */
    private final StatusSignal<AngularAcceleration> accelerationLinearSignal;
    /** A signal containing the applied voltage of the motor */
    private final StatusSignal<Voltage> voltageLinearSignal;
    /** A signal containing the applied voltage of the motor */
    private final StatusSignal<Voltage> voltageRollerSignal;

    /** The System Identification (SysId) routine of the intake */
    private final SysIdRoutine sysIdRoutine;
    /** The mutable voltage used when running a SysId routine */
    private final MutVoltage sysIdAppliedVoltageMeasure = Volts.mutable(0);
    /** The mutable position used when running a SysId routine */
    private final MutDistance sysIdPositionMeasure = Meters.mutable(0);
    /** The mutable velocity used when running a SysId routine */
    private final MutLinearVelocity sysIdVelocityMeasure = MetersPerSecond.mutable(0);

    /** The simulation representation of the linear intake extension */
    private final LinearSystemSim<N2, N1, N2> sim = new LinearSystemSim<>(
            LinearSystemId.createElevatorSystem(
                    LINEAR.MOTOR_GEARBOX_REPR,
                    LINEAR.MASS.in(Kilograms),
                    LINEAR.PINION_PITCH_DIAMETER.div(2.0).in(Meters),
                    LINEAR.GEAR_RATIO));

    /** Whether the intake is at stow */
    @Log
    public final Trigger isStowed;
    /** Whether the intake is at zero position */
    @Log
    public final Trigger isZeroed;

    @Log
    public final Trigger isAtGoal;

    /** Whether the subsystem has been zeroed. Always true in sim */
    private boolean initialized = RobotBase.isSimulation();

    /** Initialize the intake */
    public Intake() {
        // Linear movement
        leftLinearMotor = new TalonFX(LINEAR.CAN_ID_LEFT, LINEAR.CAN_BUS);
        rightLinearMotor = new TalonFX(LINEAR.CAN_ID_RIGHT, LINEAR.CAN_BUS);
        TalonFXConfiguration linearMotorsConfig = new TalonFXConfiguration();

        if (RobotBase.isReal()) {
            linearMotorsConfig.CurrentLimits
                    .withStatorCurrentLimit(LINEAR.CURRENT_LIMIT)
                    .withStatorCurrentLimitEnable(true);
        }
        linearMotorsConfig.Feedback.withSensorToMechanismRatio(LINEAR.GEAR_RATIO);
        linearMotorsConfig.MotorOutput
                .withInverted(LINEAR.LEFT_INVERSION)
                .withNeutralMode(NeutralModeValue.Coast);
        linearMotorsConfig.Slot0.withKP(LINEAR.kP).withKI(LINEAR.kI).withKD(LINEAR.kD).withKG(LINEAR.kG)
                .withKS(LINEAR.kS).withKV(LINEAR.kV).withKA(LINEAR.kA);

        leftLinearMotor.getConfigurator().apply(linearMotorsConfig);
        linearMotorsConfig.MotorOutput.withInverted(LINEAR.RIGHT_INVERSION);
        linearMotorsConfig.CurrentLimits.withStatorCurrentLimit(60); // right_cur
        rightLinearMotor.getConfigurator().apply(linearMotorsConfig);

        positionLinearSignal = leftLinearMotor.getPosition();
        velocityLinearSignal = leftLinearMotor.getVelocity();
        accelerationLinearSignal = leftLinearMotor.getAcceleration();
        voltageLinearSignal = leftLinearMotor.getMotorVoltage();

        SignalManager.register(LINEAR.CAN_BUS, positionLinearSignal, velocityLinearSignal, accelerationLinearSignal,
                voltageLinearSignal);

        sysIdRoutine = new SysIdRoutine(
                new SysIdRoutine.Config(Volts.of(.5).per(Second), Volts.of(2), Seconds.of(5),
                        (state) -> SignalLogger.writeString("state", state.toString())),
                new SysIdRoutine.Mechanism(
                        (Voltage volts) -> setVoltage(volts),
                        log -> {
                            log.motor("intake_linearMotors")
                                    .voltage(sysIdAppliedVoltageMeasure
                                            .mut_replace(voltageLinearSignal.getValueAsDouble(), Volts))
                                    .linearPosition(sysIdPositionMeasure.mut_replace(getPosition().in(Meters), Meters))
                                    .linearVelocity(
                                            sysIdVelocityMeasure.mut_replace(
                                                    velocityLinearSignal.getValueAsDouble()
                                                            * LINEAR.PINION_PITCH_CIRCUMFERENCE.in(Meters)
                                                            * Math.cos(LINEAR.RACK_ANGLE.in(Radians)),
                                                    MetersPerSecond));
                        },
                        this));

        // Rollers
        leftRollerMotor = new TalonFX(ROLLER.CAN_ID_LEFT, ROLLER.CAN_BUS);
        rightRollerMotor = new TalonFX(ROLLER.CAN_ID_RIGHT, ROLLER.CAN_BUS);
        TalonFXConfiguration rollerMotorsConfig = new TalonFXConfiguration();

        if (RobotBase.isReal()) {
            rollerMotorsConfig.CurrentLimits
                    .withStatorCurrentLimit(ROLLER.CURRENT_LIMIT)
                    .withStatorCurrentLimitEnable(true);
        }

        rollerMotorsConfig.MotorOutput
                .withInverted(ROLLER.INVERSION)
                .withNeutralMode(NeutralModeValue.Brake);

        leftRollerMotor.getConfigurator().apply(rollerMotorsConfig);
        rightRollerMotor.getConfigurator().apply(rollerMotorsConfig);

        rightRollerMotor.setControl(new Follower(ROLLER.CAN_ID_LEFT, MotorAlignmentValue.Opposed));

        voltageRollerSignal = leftRollerMotor.getMotorVoltage();

        SignalManager.register(ROLLER.CAN_BUS, voltageRollerSignal);

        isStowed = new Trigger(
                () -> goalPosition.in(Meters) <= LINEAR.POSITION.STOW.value.plus(LINEAR.TOLERANCE).in(Meters)); // TODO
                                                                                                                // make
                                                                                                                // consistent
        isZeroed = new Trigger(
                () -> getPosition().in(Meters) <= LINEAR.POSITION.ZERO.value.plus(LINEAR.TOLERANCE).in(Meters));

        isAtGoal = new Trigger(() -> atGoal());

        // setDefaultCommand(Commands.idle(this).alongWith(runRollersCommand()));
        new Trigger(DriverStation::isEnabled).onTrue(Commands.runOnce(() -> goalPosition = getPosition()))
                .whileTrue(runRollersCommand());
        isAtGoal.whileFalse(moveToCurrentGoalCommand());
    }

    /** Update simulation specific stuff */
    @Override
    public void simulationPeriodic() {
        sim.setInput(leftLinearMotor.getSimState().getMotorVoltage());
        sim.update(0.020);

        leftLinearMotor.getSimState().setRawRotorPosition(
                sim.getOutput(0) / LINEAR.PINION_PITCH_CIRCUMFERENCE.in(Meters) * LINEAR.GEAR_RATIO);
        leftLinearMotor.getSimState()
                .setRotorVelocity(sim.getOutput(1) / LINEAR.PINION_PITCH_CIRCUMFERENCE.in(Meters) * LINEAR.GEAR_RATIO);
        rightLinearMotor.getSimState().setRawRotorPosition(
                sim.getOutput(0) / LINEAR.PINION_PITCH_CIRCUMFERENCE.in(Meters) * LINEAR.GEAR_RATIO);
        rightLinearMotor.getSimState()
                .setRotorVelocity(sim.getOutput(1) / LINEAR.PINION_PITCH_CIRCUMFERENCE.in(Meters) * LINEAR.GEAR_RATIO);
    }

    // HORIZONTAL distance
    @Log
    @Override
    public Distance getPosition() {
        return Meters.of(positionLinearSignal.getValue().in(Rotations)
                * LINEAR.PINION_PITCH_CIRCUMFERENCE.in(Meters) * Math.cos(LINEAR.RACK_ANGLE.in(Radians)));
    }

    @Override
    public void resetPosition() {
        leftLinearMotor.setPosition(Rotations.of(LINEAR.POSITION.ZERO.value.in(Meters)
                / LINEAR.PINION_PITCH_CIRCUMFERENCE.in(Meters) / Math.cos(LINEAR.RACK_ANGLE.in(Radians))));
        rightLinearMotor.setPosition(Rotations.of(LINEAR.POSITION.ZERO.value.in(Meters)
                / LINEAR.PINION_PITCH_CIRCUMFERENCE.in(Meters) / Math.cos(LINEAR.RACK_ANGLE.in(Radians))));

        initialized = true;
    }

    @Override
    public void setVoltage(Voltage voltage) {
        leftLinearMotor.setControl(linearVoltageRequest
                .withOutput(Utils.applySoftStops(Volts.of(MathUtil.clamp(voltage.in(Volts), -12, 12)), getPosition(),
                        LINEAR.POSITION.MIN.value, LINEAR.POSITION.MAX.value)));
        rightLinearMotor.setControl(linearVoltageRequest
                .withOutput(Utils.applySoftStops(Volts.of(MathUtil.clamp(voltage.in(Volts), -12, 12)), getPosition(),
                        LINEAR.POSITION.MIN.value, LINEAR.POSITION.MAX.value)));
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        return run(() -> {
            leftLinearMotor.setControl(positionRequest.withPosition(
                    Utils.applySoftStops(goalPosition, LINEAR.POSITION.MIN.value, LINEAR.POSITION.MAX.value).in(Meters)
                            / LINEAR.PINION_PITCH_CIRCUMFERENCE.in(Meters) / Math.cos(LINEAR.RACK_ANGLE.in(Radians))));
            rightLinearMotor.setControl(positionRequest.withPosition(
                    Utils.applySoftStops(goalPosition, LINEAR.POSITION.MIN.value, LINEAR.POSITION.MAX.value).in(Meters)
                            / LINEAR.PINION_PITCH_CIRCUMFERENCE.in(Meters) / Math.cos(LINEAR.RACK_ANGLE.in(Radians))));
        }).withName("intake.moveToCurrentGoal");
    }

    @Override
    public Command moveToPositionCommand(Supplier<LINEAR.POSITION> goalPositionSupplier) {
        return Commands.runOnce(() -> {
            goalPosition = goalPositionSupplier.get().value;
        }).andThen(moveToCurrentGoalCommand()).until(this::atGoal).withName("intake.moveToPosition");
    }

    // HORIZONTAL distance
    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Distance> goalPositionSupplier) {
        return Commands.runOnce(() -> {
            goalPosition = goalPositionSupplier.get();
        }).andThen(moveToCurrentGoalCommand()).until(this::atGoal).withName("intake.moveToArbitraryPosition");
    }

    // HORIZONTAL distance
    @Override
    public Command movePositionDeltaCommand(Supplier<Distance> delta) {
        return Commands.runOnce(() -> {
            goalPosition = goalPosition.plus(delta.get());
        }).andThen(moveToCurrentGoalCommand()).until(this::atGoal).withName("intake.moveToPositionDelta");
    }

    @Override
    public Command holdCurrentPositionCommand() {
        return Commands.runOnce(() -> {
            goalPosition = getPosition();
        }).andThen(moveToCurrentGoalCommand()).withName("intake.holdCurrentPosition");
    }

    @Override
    public Command resetPositionCommand() {
        return runOnce(() -> resetPosition()).withName("intake.resetPosition");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(
                () -> setVoltage(Volts.of(speed.get() * 12.0)),
                () -> setVoltage(Volts.zero()))
                .withName("intake.setOverridenSpeed");
    }

    @Override
    public Command coastMotorsCommand() {
        return runEnd(() -> {
            leftLinearMotor.stopMotor();
            rightLinearMotor.stopMotor();
            leftLinearMotor.setNeutralMode(NeutralModeValue.Coast);
            rightLinearMotor.setNeutralMode(NeutralModeValue.Coast);
        }, () -> {
            leftLinearMotor.setNeutralMode(NeutralModeValue.Brake);
            rightLinearMotor.setNeutralMode(NeutralModeValue.Brake);

            goalPosition = getPosition();
        }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming).withName("intake.coastMotors");
    }

    /**
     * Creates a command that toggles the state of the intake between extended and
     * stow
     * 
     * @return the command
     */
    public Command toggleExtensionCommand() {
        return Commands.either(
                moveToPositionCommand(() -> LINEAR.POSITION.EXTENDED).withTimeout(0.5),
                moveToPositionCommand(() -> LINEAR.POSITION.STOW).withTimeout(0.5),
                isStowed).withName("intake.toggleExtension");
    }

    /**
     * Creates a command that moves the intake in and out to shuffle the Fuel
     * 
     * @return the command
     */
    public Command shuffleCommand() {
        return Commands.repeatingSequence(
                moveToPositionCommand(() -> LINEAR.POSITION.STOW).withTimeout(0.5),
                Commands.waitSeconds(0.2),
                // Commands.deadline(
                //         Commands.waitUntil(isStowed),
                //         Commands.repeatingSequence(
                //                 Commands.waitSeconds(0.1),
                //                 movePositionDeltaCommand(() -> Inches.of(-1.0)).withTimeout(0.5))),
                moveToPositionCommand(() -> LINEAR.POSITION.EXTENDED).withTimeout(0.5))
                .withName("intake.shuffle");
    }

    /**
     * A command to run the WPILib System Identification routine quasistatically in
     * the desired direction
     * 
     * @param direction the desired direction
     * @return the command
     */
    public Command sysIdQuasistaticCommand(SysIdRoutine.Direction direction) {
        return sysIdRoutine.quasistatic(direction).withName("intake.sysIdQuasistatic");
    }

    /**
     * A command to run the WPILib System Identification routine dynamically in the
     * desired direction
     * 
     * @param direction the desired direction
     * @return the command
     */
    public Command sysIdDynamicCommand(SysIdRoutine.Direction direction) {
        return sysIdRoutine.dynamic(direction).withName("intake.sysIdDynamic");
    }

    /**
     * A method to return whether the intake is at its target position
     * 
     * @return true if yes, false otherwise
     */
    @Log
    public boolean atGoal() {
        return getPosition().isNear(goalPosition, LINEAR.TOLERANCE);
    }

    /**
     * Get the pose of the intake
     * 
     * @return the pose
     */
    @Log(groups = "components")
    public Pose3d getComponentPose() {
        return new Pose3d(Inches.of(11.407).plus(getPosition()), Inches.zero(),
                Inches.of(10.667).plus(getPosition().unaryMinus().times(Math.tan(LINEAR.RACK_ANGLE.in(Radians)))),
                new Rotation3d());
    }

    /**
     * A method to return whether the intake has been zeroed
     * 
     * @return true if yes, false otherwise
     */
    public boolean getInitialized() {
        return initialized;
    }

    @Override
    public Command runRollersCommand() {
        return Commands.runEnd(
                () -> leftRollerMotor.setControl(rollerVoltageRequest.withOutput(ROLLER.FORWARD_VOLTAGE)),
                () -> leftRollerMotor.stopMotor()).withName("intake.runRollers");
    }

    @Override
    public Command reverseRollersCommand() {
        return Commands.runEnd(
                () -> leftRollerMotor.setControl(rollerVoltageRequest.withOutput(ROLLER.REVERSE_VOLTAGE)),
                () -> leftRollerMotor.stopMotor()).withName("intake.reverseRollers");
    }

    @Override
    public Command stopRollersCommand() {
        return Commands.run(() -> leftRollerMotor.stopMotor()).withName("intake.stopRollers");
    }
}