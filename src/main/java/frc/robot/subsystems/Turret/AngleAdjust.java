package frc.robot.subsystems.Turret;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.Turret.AngleAdjust.Constants.*;

import java.util.function.Supplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.subsystems.BasePivot;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Turret.AngleAdjust.Constants.POSITIONS;

@LoggedObject
public class AngleAdjust extends SubsystemBase implements BasePivot<POSITIONS> {
    // Constants for angle adjustsubsystem
    public static final class Constants {
        public enum POSITIONS {
            MINIMUM(Degrees.of(14.0)),
            MAXIMUM(Degrees.of(45.0)),
            STOWED(MINIMUM.position);

            public final Angle position;

            private POSITIONS(Angle position) {
                this.position = position;
            }
        }

        // CAN IDs for angle adjustmotors
        public static final int ANGLE_ADJUST_ID = 16;

        // Current limits for angle adjustmotors
        public static final Current CURRENT_LIMIT_SUPPLY = Amps.of(40);

        // Angle adjust canbus name
        public static final String CANBUS = "canivore";

        // Angle adjust inversions
        public static final InvertedValue ANGLE_ADJUST_INVERTED = InvertedValue.CounterClockwise_Positive;

        // Angle adjust sensor to mechanism ratio
        public static final double SENSOR_TO_MECHANISM_RATIO = 12.25;

        // Angle adjust gains
        public static final double KP = 0.0;
        public static final double KD = 0.0;
        public static final double KS = 0.0;
        public static final double KV = 0.0;
        public static final double KA = 0.0;
        public static final double SIMKP = 2500.0;
        public static final double SIMKD = 100.0;
        public static final double SIMKG = 4.0;

        // Angle adjust max velo and accel
        public static final AngularVelocity MAX_VELOCITY = RotationsPerSecond.of(5);
        public static final AngularAcceleration MAX_ACCELERATION = RotationsPerSecondPerSecond.of(10.0);

        // Angle adjust tolerance
        public static final Angle TOLERANCE = Degrees.of(3);

        // Intake linear system characteristics for simulation
        public static final DCMotor GEARBOX = DCMotor.getKrakenX60(1);

        // Angle adjust system characteristics for simulation
        public static final Distance ARM_LENGTH = Meters.of(.2);
        public static final Mass ARM_MASS = Kilograms.of(0.907185);
        public static final MomentOfInertia MOI = KilogramSquareMeters
                .of(SingleJointedArmSim.estimateMOI(ARM_LENGTH.in(Meters), ARM_MASS.in(Kilograms)));
    }

    @Log
    private TalonFX angleAdjustMotor;
    private MotionMagicTorqueCurrentFOC angleAdjustControl;

    private SingleJointedArmSim angleAdjustSim = new SingleJointedArmSim(
            GEARBOX, SENSOR_TO_MECHANISM_RATIO, MOI.in(KilogramSquareMeters), ARM_LENGTH.in(Meters),
            POSITIONS.MINIMUM.position.in(Radians), POSITIONS.MAXIMUM.position.in(Radians), true,
            POSITIONS.STOWED.position.in(Radians));
    
    @Log
    private Angle goalAngle = POSITIONS.STOWED.position;

    public AngleAdjust() {
        angleAdjustMotor = new TalonFX(ANGLE_ADJUST_ID, CANBUS);
        angleAdjustControl = new MotionMagicTorqueCurrentFOC(POSITIONS.MINIMUM.position);

        TalonFXConfiguration angleAdjustConfig = new TalonFXConfiguration();
        angleAdjustConfig.MotorOutput.withNeutralMode(NeutralModeValue.Brake);

        angleAdjustConfig.Slot0
                .withKP(KP)
                .withKD(KD)
                .withKS(KS)
                .withKV(KV)
                .withKA(KA)
                .withGravityType(GravityTypeValue.Arm_Cosine);
        angleAdjustConfig.Slot1
                .withKP(SIMKP)
                .withKD(SIMKD)
                .withKG(SIMKG)
                .withGravityType(GravityTypeValue.Arm_Cosine);
        angleAdjustConfig.MotionMagic
                .withMotionMagicCruiseVelocity(MAX_VELOCITY.in(RotationsPerSecond))
                .withMotionMagicAcceleration(MAX_ACCELERATION.in(RotationsPerSecondPerSecond));

        if (RobotBase.isReal()) {
            angleAdjustConfig.CurrentLimits.withSupplyCurrentLimit(CURRENT_LIMIT_SUPPLY);
            angleAdjustConfig.CurrentLimits.withSupplyCurrentLimitEnable(true);
        } else {
            angleAdjustControl.withSlot(1);
        }
        angleAdjustConfig.Feedback.withSensorToMechanismRatio(SENSOR_TO_MECHANISM_RATIO);
        angleAdjustConfig.MotorOutput.withInverted(ANGLE_ADJUST_INVERTED);
        angleAdjustMotor.getConfigurator().apply(angleAdjustConfig);


    }

    @Log
    @Override
    public Angle getPosition() {
        return angleAdjustMotor.getPosition().getValue();
    }

    @Log
    public boolean atGoal() {
        return getPosition().isNear(goalAngle, TOLERANCE);
    }

    @Override
    public void resetPosition() {
        angleAdjustMotor.setPosition(POSITIONS.STOWED.position);
    }

    @Override
    public void setVoltage(Voltage voltage) {
        angleAdjustMotor.setControl(new VoltageOut(voltage));
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        return run(() -> {
            angleAdjustMotor.setControl(angleAdjustControl.withPosition(goalAngle));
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
            angleAdjustMotor.stopMotor();
            angleAdjustMotor.setNeutralMode(NeutralModeValue.Coast);
        }, () -> {
            angleAdjustMotor.setNeutralMode(NeutralModeValue.Brake);
            goalAngle = getPosition();
        }).withName("Coasting motors");
    }


     @Override
     public void simulationPeriodic() {
        angleAdjustSim.setInput(angleAdjustMotor.getSimState().getMotorVoltage());
        angleAdjustSim.update(0.02);
        angleAdjustMotor.getSimState().setRawRotorPosition(angleAdjustSim.getAngleRads()/(Math.PI*2)*SENSOR_TO_MECHANISM_RATIO);
        angleAdjustMotor.getSimState().setRotorVelocity(angleAdjustSim.getVelocityRadPerSec()/(Math.PI*2)*SENSOR_TO_MECHANISM_RATIO);
     }
}
