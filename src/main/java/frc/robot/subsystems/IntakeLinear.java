package frc.robot.subsystems;

import java.util.function.Supplier;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.techhounds.houndutil.houndlib.subsystems.BaseLinearMechanism;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Inches;
import static frc.robot.subsystems.IntakeLinear.Constants.*;
@LoggedObject
public class IntakeLinear extends SubsystemBase implements BaseLinearMechanism<Positions>{
    //Constants for intake linear subsystem
    public static final class Constants{
        public enum Positions {
            RETRACTED(Inches.of(0)), 
            EXTENDED(Inches.of(12)),
            STOWED(Inches.of(2));

            public final Distance position;
            private Positions(Distance position) {
                this.position = position;
            }
        }

        //CAN IDs for intake linear motors
        public static final int LEFT_LINEAR_ID = 0;
        public static final int RIGHT_LINEAR_ID = 0;

        //Current limits for intake linear motors
        public static final Current LINEAR_CURRENT_LIMIT_STATOR = Amps.of(50);

        //Intake linear canbus name
        public static final String LINEAR_CANBUS = "canivore";

        //Intake linear inversions
        public static final InvertedValue INTAKE_LINEAR_RIGHT_INVERTED = InvertedValue.CounterClockwise_Positive;
        public static final InvertedValue INTAKE_LINEAR_LEFT_INVERTED = InvertedValue.Clockwise_Positive;

        //Intake linear sensor to mechanism ratio 
        public static final double LINEAR_SENSOR_TO_MECHANISM_RATIO = 48.0/11.0;
        public static final double ROTATIONS_TO_DISTANCE_RATIO = 1.0;
    }
    @Log
    private TalonFX leftLinear;
    @Log
    private TalonFX rightLinear;

    @Override
    public Distance getPosition() {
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
    public Command moveToPositionCommand(Supplier goalPositionSupplier) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'moveToPositionCommand'");
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier goalPositionSupplier) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'moveToArbitraryPositionCommand'");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier delta) {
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
