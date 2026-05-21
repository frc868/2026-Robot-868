package frc.robot.subsystems;

import java.util.function.Supplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.subsystems.BaseLinearMechanism;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.IntakeLinear.Constants.POSITIONS;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.IntakeLinear.Constants.*;
@LoggedObject
public class IntakeLinear extends SubsystemBase implements BaseLinearMechanism<POSITIONS>{
    //Constants for intake linear subsystem
    public static final class Constants{
        public enum POSITIONS {
            RETRACTED(Inches.of(0)), 
            EXTENDED(Inches.of(12)),
            STOWED(Inches.of(2));

            public final Distance position;
            private POSITIONS(Distance position) {
                this.position = position;
            }
        }

        //CAN IDs for intake linear motors
        public static final int LEFT_ID = 2;
        public static final int RIGHT_ID = 7;

        //Current limits for intake linear motors
        public static final Current CURRENT_LIMIT_STATOR = Amps.of(60);

        //Intake linear canbus name
        public static final String CANBUS = "canivore";

        //Intake linear inversions
        public static final InvertedValue RIGHT_INVERTED = InvertedValue.CounterClockwise_Positive;
        public static final InvertedValue LEFT_INVERTED = InvertedValue.Clockwise_Positive;

        //Intake linear sensor to mechanism ratio 
        public static final double SENSOR_TO_MECHANISM_RATIO = 48.0/11.0;
        public static final double ROTATIONS_TO_DISTANCE_RATIO = Math.PI*Math.cos(11.9089 *Math.PI/180.0);

        //Intake linear gains
        public static final double KP = 0.0;
        public static final double KD = 0.0;
        public static final double KS = 0.0;
        public static final double KV = 0.0;
        public static final double KA = 0.0;

    }
    //Creates things to be later configured
    //Intake linear motors
    @Log
    private TalonFX leftLinear;
    @Log
    private TalonFX rightLinear;
    //Intake linear control
    //Motion Magic Torque Current FOC is used because it allows for smooth trapezoidal motion profiling
    //and also uses torque current which is technically optimal for counteracting forces using feedforward,
    //ex: because gravity applies a constant force, we want the kG to apply a constant torque to counteract that force
    //because torque is porportional to current, current is the best option for this control loop
    private MotionMagicTorqueCurrentFOC linearControl;
    //Intake linear goal position
    @Log
    private Distance goalPosition = Inches.zero();
    public IntakeLinear() {
        //Initializes intake linear motors
        leftLinear = new TalonFX(Constants.LEFT_ID,Constants.CANBUS);
        rightLinear = new TalonFX(Constants.RIGHT_ID,Constants.CANBUS);
        //Configures intake linear motors
        TalonFXConfiguration linearConfig = new TalonFXConfiguration();
        linearConfig.MotorOutput.withNeutralMode(NeutralModeValue.Coast);
        linearConfig.Slot0
            .withKP(KP)
            .withKD(KD)
            .withKS(KS)
            .withKV(KV)
            .withKA(KA);
        if(RobotBase.isReal()){
            linearConfig.CurrentLimits.withStatorCurrentLimit(CURRENT_LIMIT_STATOR);
            linearConfig.CurrentLimits.withStatorCurrentLimitEnable(true);
        }
        linearConfig.Feedback.withSensorToMechanismRatio(SENSOR_TO_MECHANISM_RATIO);
        linearConfig.MotorOutput.withInverted(LEFT_INVERTED);
        leftLinear.getConfigurator().apply(linearConfig);
        linearConfig.MotorOutput.withInverted(RIGHT_INVERTED);
        rightLinear.getConfigurator().apply(linearConfig);
        //Initializes intake linear control
        linearControl = new MotionMagicTorqueCurrentFOC(Radians.zero());
    }

    @Override
    public Distance getPosition() {
        return Inches.of(rightLinear.getPosition().getValue().plus(leftLinear.getPosition().getValue()).in(Rotations)*ROTATIONS_TO_DISTANCE_RATIO/2.0);
    }

    @Override
    public void resetPosition() {
        rightLinear.setPosition(Rotations.zero());
        leftLinear.setPosition(Rotations.zero());
    }

    @Override
    public void setVoltage(Voltage voltage) {
        VoltageOut setVoltage = new VoltageOut(voltage);
        rightLinear.setControl(setVoltage);
        leftLinear.setControl(setVoltage);
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        return run(() -> {
            Angle goalAngle = Rotations.of(goalPosition.in(Inches)/ROTATIONS_TO_DISTANCE_RATIO);
            rightLinear.setControl(linearControl.withPosition(goalAngle));
            leftLinear.setControl(linearControl.withPosition(goalAngle));
        }).withName("Moving to current goal");
    }

    @Override
    public Command moveToPositionCommand(Supplier<POSITIONS> goalPositionSupplier) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'moveToPositionCommand'");
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Distance> goalPositionSupplier) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'moveToArbitraryPositionCommand'");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Distance> delta) {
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
    public Command setOverridenSpeedCommand(Supplier speed) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'setOverridenSpeedCommand'");
    }

    @Override
    public Command coastMotorsCommand() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'coastMotorsCommand'");
    }
    
}
