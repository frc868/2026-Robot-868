package frc.robot.subsystems;

import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.RunCommand;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.Intake.Constants.*;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.subsystems.BaseLinearMechanism;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

public class Intake extends SubsystemBase implements BaseLinearMechanism<INTAKE_POSITIONS>{
    public static final class Constants {
        public static enum INTAKE_POSITIONS{
            EXTENDED(Meters.of(0)),
            RETRACTED(Meters.of(0));

            public final Distance value;

            private INTAKE_POSITIONS(Distance value){
                this.value = value;
            }
        }
    }

    @Override
    public Distance getPosition(){
        // TODO: Implement actual position reading
        return Meters.of(0);
    }

    @Override
    public void resetPosition() {
        // TODO: Implement position reset (typically to a hard stop)
    }

    @Override
    public void setVoltage(Voltage voltage) {
        // TODO: Implement voltage setting with safeties and clamping
        // Clamp voltage between -12V and 12V
        // Apply voltage to motor controllers
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        // TODO: Implement command that moves to the currently set goal position
        // Should use PID or profiled PID control
        return new RunCommand(() -> {
            // Placeholder: Apply voltage to reach goal position
        }, this);
    }

    @Override
    public Command moveToPositionCommand(Supplier<INTAKE_POSITIONS> goalPositionSupplier) {
        // TODO: Implement command that moves to a specific setpoint position
        return new RunCommand(() -> {
            // Set goal position from supplier
            // Move to that position
        }, this).until(() -> {
            // Check if position has been reached
            return false; // TODO: Implement position check
        });
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Distance> goalPositionSupplier) {
        // TODO: Implement command that moves to an arbitrary position
        return new RunCommand(() -> {
            // Set goal position from supplier
            // Move to that position
        }, this).until(() -> {
            // Check if position has been reached
            return false; // TODO: Implement position check
        });
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Distance> delta) {
        // TODO: Implement command that moves by a delta from current position
        return new RunCommand(() -> {
            // Calculate new position = current position + delta
            // Move to that position
        }, this).until(() -> {
            // Check if position has been reached
            return false; // TODO: Implement position check
        });
    }

    @Override
    public Command holdCurrentPositionCommand() {
        // TODO: Implement command that holds the current position
        return new RunCommand(() -> {
            // Set goal to current position and maintain it
        }, this);
    }

    @Override
    public Command resetPositionCommand() {
        // TODO: Implement instantaneous command to reset position
        return runOnce(() -> {
            resetPosition();
        });
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        // TODO: Implement manual speed control command
        return new RunCommand(() -> {
            // Convert speed [-1, 1] to voltage and apply via setVoltage()
            double speedValue = speed.get();
            // Clamp speed to [-1, 1]
            speedValue = Math.max(-1.0, Math.min(1.0, speedValue));
            setVoltage(Volts.of(speedValue * 12.0));
        }, this);
    }

    @Override
    public Command coastMotorsCommand() {
        // TODO: Implement command to coast motors (allow manual movement)
        return new RunCommand(() -> {
            // Set motors to coast mode
            // Stop applying voltage
            setVoltage(Volts.of(0));
        }, this).withInterruptBehavior(Command.InterruptionBehavior.kCancelIncoming);
    }
}