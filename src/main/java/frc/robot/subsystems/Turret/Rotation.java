package frc.robot.subsystems.turret;

import static edu.wpi.first.units.Units.*;

import java.util.function.Supplier;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.subsystems.BasePivot;
import com.techhounds.houndutil.houndlog.annotations.Log;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.turret.Rotation.Constants.*;

public class Rotation extends SubsystemBase implements BasePivot<POSITION>{
    public static final class Constants {
        public enum POSITION {
            ZERO(Degrees.of(0.0)),
            STOW(Degrees.of(-45.0)),
            MIN(Degrees.of(-280.0)),
            MAX(Degrees.of(230.0));

            public final Angle value;

            private POSITION(Angle value) {
                this.value = value;
            }
        }


        public static final int CAN_ID = 13;

        // Supply current limit applied on real robot
        public static final Current CURRENT_LIMIT = Amps.of(80);

        // CAN bus name
        public static final String CAN_BUS = "canivore";

        // Motor inversion so rollers spin in correct intake direction
        public static final InvertedValue INVERTED = InvertedValue.CounterClockwise_Positive;

        // Gear ratio between sensor and roller mechanism
        public static final double GEAR_RATIO = 54.0/1.0;

        // PID + feedforward gains for velocity control
        public static final double ROTATION_kP = 0.0;
        public static final double ROTATION_kI = 0.0;
        public static final double ROTATION_kD = 0.0;
        public static final double ROTATION_kA = 0.0;
        public static final double ROTATION_kS = 0.0;
        public static final double ROTATION_kV = 0.0;
        public static final double ROTATION_SIM_kP = 0.0;

        // Motor model used for simulation
        public static final DCMotor ROTATION_MOTOR = DCMotor.getKrakenX60Foc(1);

        public static final Angle TOLERANCE = Degrees.of(7.5);

        public static final AngularVelocity MAX_VELOCITY = RotationsPerSecond.of(2.66);

        public static final AngularAcceleration MAX_ACCELERATION = DegreesPerSecondPerSecond.of(Double.MAX_VALUE);

        public static final Distance ARM_LENGTH = Meters.of(0.15);

        public static final Mass MASS = Pounds.of(8.107);

    }

    @Log
    private final TalonFX motor;

    private VelocityTorqueCurrentFOC RotationControl;
    
    private final StatusSignal<Angle> positionSignal;
    private final StatusSignal<AngularVelocity> velocitySignal;
    private final StatusSignal<AngularAcceleration> accelerationSignal;
    private final StatusSignal<Voltage> voltageSignal;

    public Rotation() {
        // Initialize Rotation motor
        motor = new TalonFX(Constants.CAN_ID, Constants.CAN_BUS);

        positionSignal = motor.getPosition();
        velocitySignal = motor.getVelocity();
        accelerationSignal = motor.getAcceleration();
        voltageSignal = motor.getMotorVoltage();

        // Configure motor
        TalonFXConfiguration rotationConfig = new TalonFXConfiguration();

        // Enable Coast mode so rollers facilitate motion when idle
        rotationConfig.MotorOutput.withNeutralMode(NeutralModeValue.Coast);

        // Only apply current limits on real hardware to prevent simulation issues
        if (RobotBase.isReal()) {
            rotationConfig.CurrentLimits.withSupplyCurrentLimit(Constants.CURRENT_LIMIT);
            rotationConfig.CurrentLimits.withSupplyCurrentLimitEnable(true);
        } else {
            RotationControl.withSlot(1);
        }
        // Configure velocity PID + feedforward gains
        rotationConfig.Slot0
                .withKP(Constants.ROTATION_kP)
                .withKI(Constants.ROTATION_kI)
                .withKD(Constants.ROTATION_kD)
                .withKS(Constants.ROTATION_kS)
                .withKV(Constants.ROTATION_kV)
                .withKA(Constants.ROTATION_kA);
        rotationConfig.Slot1
                .withKP(Constants.ROTATION_SIM_kP);

        // Configure gear ratio
        rotationConfig.Feedback.withSensorToMechanismRatio(Constants.GEAR_RATIO);
        // Apply configuration to motor with inversion for correct intake direction when
        // positive voltage is applied
        rotationConfig.MotorOutput.withInverted(Constants.INVERTED);
        motor.getConfigurator().apply(rotationConfig);

        // Initialize velocity control request
        RotationControl = new VelocityTorqueCurrentFOC(RotationsPerSecond.zero());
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
    public Command moveToPositionCommand(Supplier<POSITION> goalPositionSupplier) {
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
    }
    
}
