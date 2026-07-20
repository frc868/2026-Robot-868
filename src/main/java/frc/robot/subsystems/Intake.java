package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.Intake.Constants.*;

import java.util.function.Supplier;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DynamicMotionMagicVoltage;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.HoundConstants;
import com.techhounds.houndutil.houndlib.Utils;
import com.techhounds.houndutil.houndlib.commands.ContinuousConditionalCommand;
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
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

/** The linearly extending intake of the robot. */
@LoggedObject
public class Intake extends SubsystemBase implements BaseIntake, BaseLinearMechanism<LINEAR.POSITION> {
    /** The unchanging variables of this mechanism. */
    public static final class Constants {
        /** The variables for the linear extension of the intake. */
        public static final class LINEAR {
            /** The HORIZONTAL set positions the intake. */
            public static enum POSITION {
                EXTENDED(Inches.of(11.98)),
                ZERO(Inches.of(0.0)),
                STOW(Inches.of(3.2)),
                MIN(ZERO.value),
                MAX(EXTENDED.value),
                SHUFFLE(Inches.of(5.0));

                public final Distance value;

                private POSITION(Distance value) {
                    this.value = value;
                }
            }

            /** The CAN ID of the left linear motor. */
            public static final int CAN_ID_LEFT = 2;
            /** The CAN ID of the right linear motor. */
            public static final int CAN_ID_RIGHT = 7;
            /** The CAN bus of the linear motors. */
            public static final String CAN_BUS = "canivore";

            /** The current limit of the linear motors. */
            public static final Current CURRENT_LIMIT = Amps.of(50);

            /** The gear ratio between the linear motors and the pinion. */
            public static final double GEAR_RATIO = 48.0 / 11.0;
            /** The direction the left linear motor should spin with positive voltage. */
            public static final InvertedValue LEFT_INVERSION = InvertedValue.CounterClockwise_Positive;
            /** The direction the right linear motor should spin with positive voltage. */
            public static final InvertedValue RIGHT_INVERSION = InvertedValue.Clockwise_Positive;

            /** The S gain for the intake extension. */
            public static final double kS = RobotBase.isReal() ? 0.20 : 0.22;
            /** The V gain for the intake extension. */
            public static final double kV = RobotBase.isReal() ? 0.167 : 1.25;
            /** The G gain for the intake extension. */
            public static final double kG = RobotBase.isReal() ? 0.031 : 0.05;
            /** The A gain for the intake extension. */
            public static final double kA = RobotBase.isReal() ? 0.022 : 0.1;

            /** The P gain for the intake extension. */
            public static final double kP = RobotBase.isReal() ? 8.0 : 22.0;
            /** The I gain for the intake extension. */
            public static final double kI = RobotBase.isReal() ? 0.0 : 0.0;
            /** The D gain for the intake extension. */
            public static final double kD = RobotBase.isReal() ? 0.2 : 0.6;

            /** The acceptable linear distance from the goal position. */
            public static final Distance TOLERANCE = Inches.of(1.0);
            /** The linear cruise velocity for motion profiling. */
            public static final LinearVelocity MAX_VELOCITY = FeetPerSecond.of(5.0);
            /** The linear acceleration for motion profiling. */
            public static final LinearAcceleration MAX_ACCELERATION = FeetPerSecondPerSecond.of(5.0);

            /** The diameter of the pinion gear where the teeth mesh ('pitch diameter'). */
            public static final Distance PINION_PITCH_DIAMETER = Inches.of(1.0);
            /** The circumference of the pinion gear where the teeth mesh. */
            public static final Distance PINION_PITCH_CIRCUMFERENCE = PINION_PITCH_DIAMETER.times(Math.PI);
            /** The angle of the rack relative to horizontal. */
            public static final Angle RACK_ANGLE = Degrees.of(11.90886837);
            /** The combined mass of the moving parts. */
            public static final Mass MASS = Pounds.of(10.599);
            /** A representation of the linear motors' gearbox. */
            public static final DCMotor MOTOR_GEARBOX_REPR = DCMotor.getKrakenX44Foc(2);
        }

        /** The variables for the rollers for Fuel intaking. */
        public static final class ROLLER {
            /** The CAN ID of the left roller motor. */
            public static final int CAN_ID_LEFT = 9;
            /** The CAN ID of the right roller motor. */
            public static final int CAN_ID_RIGHT = 8;
            /** The CAN bus of the roller motors. */
            public static final String CAN_BUS = "rio";

            /** The current limit of the roller motors during teleop. */
            public static final Current CURRENT_LIMIT_TELEOP = Amps.of(40);
            /** The current limit of the roller motors during auto. */
            public static final Current CURRENT_LIMIT_AUTO = Amps.of(80);

            /** The direction the roller motors should spin with positive voltage. */
            public static final InvertedValue INVERSION = InvertedValue.CounterClockwise_Positive;

            /** The voltage used to index a Fuel into the robot in teleop. */
            public static final Voltage FORWARD_TELEOP_VOLTAGE = Volts.of(8.0);
            /** The voltage used to index a Fuel into the robot in auto. */
            public static final Voltage FORWARD_AUTO_VOLTAGE = Volts.of(12.0);
            /** The voltage used to eject a Fuel from the robot. */
            public static final Voltage REVERSE_VOLTAGE = Volts.of(-8.0);
        }
    }

    /** The motor that drives the roller on the left. */
    @Log
    private final TalonFX leftRollerMotor;
    /** The motor that drives the roller on the right. */
    @Log
    private final TalonFX rightRollerMotor;
    /** The motor that drives the linear extension on the left. */
    @Log
    private final TalonFX leftLinearMotor;
    /** The motor that drives the linear extension on the right. */
    @Log
    private final TalonFX rightLinearMotor;

    /** The position for the intake to target. */
    @Log
    private Distance goalPosition = LINEAR.POSITION.ZERO.value;

    /** The controller to request a position. */
    @Log
    private final DynamicMotionMagicVoltage positionRequest = new DynamicMotionMagicVoltage(
            Rotations.of(goalPosition.in(Meters) / LINEAR.PINION_PITCH_CIRCUMFERENCE.in(Meters)),
            RotationsPerSecond
                    .of(LINEAR.MAX_VELOCITY.in(MetersPerSecond) / LINEAR.PINION_PITCH_CIRCUMFERENCE.in(Meters)),
            RotationsPerSecondPerSecond.of(LINEAR.MAX_ACCELERATION.in(MetersPerSecondPerSecond)
                    / LINEAR.PINION_PITCH_CIRCUMFERENCE.in(Meters) / Math.cos(LINEAR.RACK_ANGLE.in(Radians))))
            .withEnableFOC(true).withUseTimesync(true);
    /** The controller to set a linear voltage. */
    @Log
    private final VoltageOut linearVoltageRequest = new VoltageOut(0.0).withEnableFOC(true).withUseTimesync(true);
    /** The controller to request neutral linear output */
    private final NeutralOut stopRequest = new NeutralOut();
    /** The controller to set a roller voltage. */
    @Log
    private final VoltageOut rollerVoltageRequest = new VoltageOut(0.0).withEnableFOC(true);

    /** A signal containing the angle of the intake pinions. */
    private final StatusSignal<Angle> positionLinearSignal;
    /** A signal containing the velocity of the intake pinions. */
    private final StatusSignal<AngularVelocity> velocityLinearSignal;
    /** A signal containing the acceleration of the intake pinions. */
    private final StatusSignal<AngularAcceleration> accelerationLinearSignal;
    /** A signal containing the applied voltage of the motor. */
    private final StatusSignal<Voltage> voltageLinearSignal;
    /** A signal containing the applied voltage of the motor. */
    private final StatusSignal<Voltage> voltageRollerSignal;

    /** The System Identification (SysId) routine of the intake. */
    private final SysIdRoutine sysIdRoutine;
    /** The mutable voltage used when running a SysId routine. */
    private final MutVoltage sysIdAppliedVoltageMeasure = Volts.mutable(0);
    /** The mutable position used when running a SysId routine. */
    private final MutDistance sysIdPositionMeasure = Meters.mutable(0);
    /** The mutable velocity used when running a SysId routine. */
    private final MutLinearVelocity sysIdVelocityMeasure = MetersPerSecond.mutable(0);

    /** The simulation representation of the linear intake extension. */
    private final LinearSystemSim<N2, N1, N2> sim = new LinearSystemSim<>(
            LinearSystemId.createElevatorSystem(
                    LINEAR.MOTOR_GEARBOX_REPR,
                    LINEAR.MASS.in(Kilograms),
                    LINEAR.PINION_PITCH_DIAMETER.div(2.0).in(Meters),
                    LINEAR.GEAR_RATIO));

    /** Whether the intake is at stow. */
    @Log
    public final Trigger isMovingToStow;
    /** Whether the intake has reached its set goal. */
    @Log
    public final Trigger isAtGoal;

    /** Whether the subsystem has been zeroed. Always true in sim. */
    private boolean initialized = RobotBase.isSimulation();

    /** Initialize the intake. */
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
                    .withStatorCurrentLimit(ROLLER.CURRENT_LIMIT_TELEOP)
                    .withStatorCurrentLimitEnable(true)
                    .withSupplyCurrentLimit(Amps.of(30.0))
                    .withSupplyCurrentLimitEnable(true);
        }

        rollerMotorsConfig.MotorOutput
                .withInverted(ROLLER.INVERSION)
                .withNeutralMode(NeutralModeValue.Coast);

        leftRollerMotor.getConfigurator().apply(rollerMotorsConfig);
        rightRollerMotor.getConfigurator().apply(rollerMotorsConfig);

        rightRollerMotor.setControl(new Follower(ROLLER.CAN_ID_LEFT, MotorAlignmentValue.Opposed));

        voltageRollerSignal = leftRollerMotor.getMotorVoltage();

        SignalManager.register(ROLLER.CAN_BUS, voltageRollerSignal);

        isMovingToStow = new Trigger(
                () -> goalPosition.isNear(LINEAR.POSITION.STOW.value, LINEAR.TOLERANCE));

        isAtGoal = new Trigger(() -> atGoal());

        new Trigger(DriverStation::isEnabled).onTrue(Commands.runOnce(() -> goalPosition = getPosition()));
                // .whileTrue(runRollersCommand());
        isAtGoal.whileFalse(moveToCurrentGoalCommand());

        RobotModeTriggers.autonomous().onTrue(setRollerCurrentCommand(ROLLER.CURRENT_LIMIT_AUTO));
        RobotModeTriggers.teleop().onTrue(setRollerCurrentCommand(ROLLER.CURRENT_LIMIT_TELEOP));
    }

    /** Update simulation specific stuff. */
    @Override
    public void simulationPeriodic() {
        sim.setInput(leftLinearMotor.getSimState().getMotorVoltage());
        sim.update(HoundConstants.LOOP_TIME.in(Seconds));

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
        if (initialized) {
            leftLinearMotor.setControl(linearVoltageRequest
                    .withOutput(Utils.applySoftStops(Volts.of(MathUtil.clamp(voltage.in(Volts), -12, 12)),
                            getPosition(), LINEAR.POSITION.MIN.value, LINEAR.POSITION.MAX.value)));
            rightLinearMotor.setControl(linearVoltageRequest
                    .withOutput(Utils.applySoftStops(Volts.of(MathUtil.clamp(voltage.in(Volts), -12, 12)),
                            getPosition(), LINEAR.POSITION.MIN.value, LINEAR.POSITION.MAX.value)));
        } else {
            leftLinearMotor.setControl(stopRequest);
            rightLinearMotor.setControl(stopRequest);
        }
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        // return run(() -> {
        //     if (initialized) {
        //         leftLinearMotor.setControl(positionRequest.withPosition(Utils
        //                 .applySoftStops(goalPosition, LINEAR.POSITION.MIN.value, LINEAR.POSITION.MAX.value).in(Meters)
        //                 / LINEAR.PINION_PITCH_CIRCUMFERENCE.in(Meters) / Math.cos(LINEAR.RACK_ANGLE.in(Radians))));
        //         rightLinearMotor.setControl(positionRequest.withPosition(Utils
        //                 .applySoftStops(goalPosition, LINEAR.POSITION.MIN.value, LINEAR.POSITION.MAX.value).in(Meters)
        //                 / LINEAR.PINION_PITCH_CIRCUMFERENCE.in(Meters) / Math.cos(LINEAR.RACK_ANGLE.in(Radians))));
        //     } else {
        //         leftLinearMotor.setControl(stopRequest);
        //         rightLinearMotor.setControl(stopRequest);
        //     }
        // })
        return Commands.idle()
        .withName("intake.moveToCurrentGoal");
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
        return startEnd(() -> {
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
     * stow.
     * 
     * @return the command
     */
    public Command toggleExtensionCommand() {
        return Commands.either(
                moveToPositionCommand(() -> LINEAR.POSITION.EXTENDED).withTimeout(0.5),
                moveToPositionCommand(() -> LINEAR.POSITION.STOW).withTimeout(0.5),
                isMovingToStow).withName("intake.toggleExtension");
    }

    /**
     * Creates a command that moves the intake in and out to shuffle the Fuel.
     * 
     * @return the command
     */
    public Command shuffleCommand() {
        return Commands.repeatingSequence(
                moveToPositionCommand(() -> LINEAR.POSITION.SHUFFLE).withTimeout(2.0).asProxy(),
                Commands.waitSeconds(0.2),
                moveToPositionCommand(() -> LINEAR.POSITION.EXTENDED).withTimeout(2.0).asProxy())
                .finallyDo(() -> moveToPositionCommand(() -> LINEAR.POSITION.EXTENDED).schedule())
                .withName("intake.shuffle");
    }

    /**
     * A command to run the WPILib System Identification routine quasistatically in
     * the desired direction.
     * 
     * @param direction the desired direction
     * @return the command
     */
    public Command sysIdQuasistaticCommand(SysIdRoutine.Direction direction) {
        return sysIdRoutine.quasistatic(direction).withName("intake.sysIdQuasistatic");
    }

    /**
     * A command to run the WPILib System Identification routine dynamically in the
     * desired direction.
     * 
     * @param direction the desired direction
     * @return the command
     */
    public Command sysIdDynamicCommand(SysIdRoutine.Direction direction) {
        return sysIdRoutine.dynamic(direction).withName("intake.sysIdDynamic");
    }

    /**
     * Get whether the intake is at its target position.
     * 
     * @return true if yes, false otherwise
     */
    @Log
    public boolean atGoal() {
        return getPosition().isNear(goalPosition, LINEAR.TOLERANCE);
    }

    /**
     * Get the pose of the intake.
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
     * Get whether the intake has been zeroed.
     * 
     * @return true if yes, false otherwise
     */
    public boolean getInitialized() {
        return initialized;
    }

    @Override
    public Command runRollersCommand() {
        // return Commands.runEnd(
        // () ->
        // leftRollerMotor.setControl(rollerVoltageRequest.withOutput(ROLLER.FORWARD_TELEOP_VOLTAGE)),
        // () -> leftRollerMotor.stopMotor()).withName("intake.runRollers");
        // return new ContinuousConditionalCommand(
        //         Commands.runEnd(
        //                 () -> leftRollerMotor
        //                         .setControl(rollerVoltageRequest.withOutput(ROLLER.FORWARD_TELEOP_VOLTAGE)),
        //                 () -> leftRollerMotor.stopMotor()),
        //         Commands.runEnd(
        //                 () -> leftRollerMotor.setControl(rollerVoltageRequest.withOutput(ROLLER.FORWARD_AUTO_VOLTAGE)),
        //                 () -> leftRollerMotor.stopMotor()),
        //         DriverStation::isTeleop);
        return Commands.none();
    }

    @Override
    public Command reverseRollersCommand() {
        return Commands.runEnd(
                () -> leftRollerMotor.setControl(rollerVoltageRequest.withOutput(ROLLER.REVERSE_VOLTAGE)),
                () -> leftRollerMotor.stopMotor())
                .beforeStarting(runRollersCommand()::cancel)
                .finallyDo(runRollersCommand()::schedule)
                .withName("intake.reverseRollers");
    }

    @Override
    public Command stopRollersCommand() {
        return Commands.run(() -> leftRollerMotor.stopMotor())
                .beforeStarting(runRollersCommand()::cancel)
                .finallyDo(runRollersCommand()::schedule)
                .withName("intake.stopRollers");
    }

    /**
     * Creates a command that sets the current limit of the rollers.
     * 
     * @param newCurrent the current to set
     * @return the command
     */
    public Command setRollerCurrentCommand(Current newCurrent) {
        return Commands.runOnce(() -> {
            leftRollerMotor.getConfigurator().apply(new CurrentLimitsConfigs().withStatorCurrentLimit(newCurrent));
            rightRollerMotor.getConfigurator().apply(new CurrentLimitsConfigs().withStatorCurrentLimit(newCurrent));
        }).withName("intake.setRollerCurrent");
    }
}