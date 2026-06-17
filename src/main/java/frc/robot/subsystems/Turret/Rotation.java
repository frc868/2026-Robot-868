package frc.robot.subsystems.Turret;

import static edu.wpi.first.units.Units.*;
import java.util.function.Supplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.subsystems.BasePivot;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Turret.Rotation.Constants.POSITIONS;
import static frc.robot.subsystems.Turret.Rotation.Constants.*;

@LoggedObject
public class Rotation extends SubsystemBase implements BasePivot<POSITIONS> {
    // Constants for rotation subsystem
    public static final class Constants {
        public enum POSITIONS {
            MINIMUM(Degrees.of(-280.0)),
            MAXIMUM(Degrees.of(230.0)),
            STOWED(Degrees.of(0.0));

            public final Angle position;

            private POSITIONS(Angle position) {
                this.position = position;
            }
        }

        // CAN IDs for rotation motors
        public static final int ROTATION_ID = 23;

        // Current limits for rotation motors
        public static final Current CURRENT_LIMIT_SUPPLY = Amps.of(40);

        // Rotation canbus name
        public static final String CANBUS = "canivore";

        // Rotation inversions
        public static final InvertedValue ROTATION_INVERTED = InvertedValue.Clockwise_Positive;

        // Rotation sensor to mechanism ratio
        public static final double SENSOR_TO_MECHANISM_RATIO = 54.0;

        // Rotation gains
        public static final double KP = 0.0;
        public static final double KD = 0.0;
        public static final double KS = 0.0;
        public static final double KV = 0.0;
        public static final double KA = 0.0;
        public static final double SIMKP = 1000.0;
        public static final double SIMKD = 100.0;
        public static final double SIMKA = 5.0;

        // Rotation max velo and accel
        public static final AngularVelocity MAX_VELOCITY = RotationsPerSecond.of(1.85);
        public static final AngularAcceleration MAX_ACCELERATION = RotationsPerSecondPerSecond.of(8.0);

        // Rotation tolerance
        public static final Angle TOLERANCE = Degrees.of(3);

        // Intake linear system characteristics for simulation
        public static final DCMotor GEARBOX = DCMotor.getKrakenX60(1);

        // Rotation system characteristics for simulation
        public static final Distance ARM_LENGTH = Meters.of(0.15);
        public static final Mass ARM_MASS = Kilograms.of(3.677);
        public static final MomentOfInertia MOI = KilogramSquareMeters
                .of(SingleJointedArmSim.estimateMOI(ARM_LENGTH.in(Meters), ARM_MASS.in(Kilograms)));
    }

    @Log
    private TalonFX rotationMotor;
    private MotionMagicTorqueCurrentFOC rotationControl;

    private SingleJointedArmSim rotationSim = new SingleJointedArmSim(
            GEARBOX, SENSOR_TO_MECHANISM_RATIO, MOI.in(KilogramSquareMeters), ARM_LENGTH.in(Meters),
            POSITIONS.MINIMUM.position.in(Radians), POSITIONS.MAXIMUM.position.in(Radians), false,
            POSITIONS.STOWED.position.in(Radians));
    @Log
    private Angle goalAngle = POSITIONS.STOWED.position;

    public Rotation() {
        rotationMotor = new TalonFX(ROTATION_ID, CANBUS);
        rotationControl = new MotionMagicTorqueCurrentFOC(POSITIONS.MINIMUM.position);

        TalonFXConfiguration rotationConfig = new TalonFXConfiguration();
        rotationConfig.MotorOutput.withNeutralMode(NeutralModeValue.Brake);

        rotationConfig.Slot0
                .withKP(KP)
                .withKD(KD)
                .withKS(KS)
                .withKV(KV)
                .withKA(KA);
        rotationConfig.Slot1
                .withKP(SIMKP)
                .withKD(SIMKD)
                .withKA(SIMKA);
        rotationConfig.MotionMagic
                .withMotionMagicCruiseVelocity(MAX_VELOCITY.in(RotationsPerSecond))
                .withMotionMagicAcceleration(MAX_ACCELERATION.in(RotationsPerSecondPerSecond));

        if (RobotBase.isReal()) {
            rotationConfig.CurrentLimits.withSupplyCurrentLimit(CURRENT_LIMIT_SUPPLY);
            rotationConfig.CurrentLimits.withSupplyCurrentLimitEnable(true);
        } else {
            rotationControl.withSlot(1);
        }
        rotationConfig.Feedback.withSensorToMechanismRatio(SENSOR_TO_MECHANISM_RATIO);
        rotationConfig.MotorOutput.withInverted(ROTATION_INVERTED);
        rotationMotor.getConfigurator().apply(rotationConfig);


        rotationMotor.setPosition(POSITIONS.STOWED.position);
    }


    @Log
    public boolean atGoal() {
        return getPosition().isNear(goalAngle, TOLERANCE);
    }

    @Override
    public void resetPosition() {
        rotationMotor.setPosition(POSITIONS.STOWED.position);
    }

    @Override
    public void setVoltage(Voltage voltage) {
        rotationMotor.setControl(new VoltageOut(voltage));
    }
    
    @Log
    @Override
    public Angle getPosition() {
        return rotationMotor.getPosition().getValue();
    }
    @Override
    public Command moveToCurrentGoalCommand() {
        return run(() -> {
            rotationMotor.setControl(rotationControl.withPosition(goalAngle));
        }).withName("Moving to current goal");
    }

    @Override
    public Command moveToPositionCommand(Supplier<POSITIONS> goalPositionSupplier) {
        return run(() -> goalAngle = goalPositionSupplier.get().position).andThen(
                moveToCurrentGoalCommand().until(this::atGoal))
                .withName("Moving to position " + goalPositionSupplier.get().name());
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Angle> goalPositionSupplier) {
        return runOnce(() -> goalAngle = goalPositionSupplier.get())
                .andThen(moveToCurrentGoalCommand().until(this::atGoal))
                .withName("Moving to arbitrary position " + goalAngle.in(Degrees) + " degrees");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Angle> deltaSupplier) {
        return runOnce(() -> goalAngle = goalAngle.plus(deltaSupplier.get()))
                .andThen(moveToCurrentGoalCommand().until(this::atGoal))
                .withName("Moving  " + deltaSupplier.get().in(Degrees) + " degrees from current position");
    }

    @Override
    public Command holdCurrentPositionCommand() {
        return runOnce(() -> goalAngle = getPosition()).andThen(moveToCurrentGoalCommand())
                .withInterruptBehavior(InterruptionBehavior.kCancelSelf).withName("Holding current position");
    }

    @Override
    public Command resetPositionCommand() {
        return runOnce(() -> resetPosition()).withName("Resetting position");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return run(() -> setVoltage(Volts.of(speed.get()*12))).withName("Setting overridden speed");
    }

    @Override
    public Command coastMotorsCommand() {
        return startEnd(() -> {
            rotationMotor.stopMotor();
            rotationMotor.setNeutralMode(NeutralModeValue.Coast);
        }, () -> {
            rotationMotor.setNeutralMode(NeutralModeValue.Brake);
            goalAngle = getPosition();
        }).withName("Coasting motors");
    }

     @Override
     public void simulationPeriodic() {
        rotationSim.setInput(rotationMotor.getSimState().getMotorVoltage());
        rotationSim.update(0.02);
        rotationMotor.getSimState().setRawRotorPosition(rotationSim.getAngleRads()/(Math.PI*2)*SENSOR_TO_MECHANISM_RATIO);
        rotationMotor.getSimState().setRotorVelocity(rotationSim.getVelocityRadPerSec()/(Math.PI*2)*SENSOR_TO_MECHANISM_RATIO);
     }

}
