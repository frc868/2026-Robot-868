package frc.robot.subsystems;

import edu.wpi.first.units.measure.Current;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.RunCommand;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.Feeder.Constants.*;

import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import java.util.function.DoubleSupplier;

public class Feeder extends SubsystemBase{
    public static final class Constants {
        public static enum SPIN_VOLTAGES {
            FORWARD(8.0),
            BACKWARD(-8.0);

            public final double value;

            private SPIN_VOLTAGES(double value){
                this.value = value;
            }
        }


        public static final int FEEDER_MOTOR_ID = 18;
        public static final Current FEEDER_CURRENT_LIMIT = Amps.of(30); // Current limit for turret motor
        public static final InvertedValue FEEDER_MOTOR_INVERTED = InvertedValue.CounterClockwise_Positive; // Motor Direction

        //public static final double MOTOR_TO_MECHANISM_RADIANS = 0;
    }


    @Log
    private final TalonFX feederMotor = new TalonFX(FEEDER_MOTOR_ID);

    private final TalonFXConfiguration feederMotorConfig = new TalonFXConfiguration();

    public Feeder(){
        feederMotorConfig.MotorOutput.withInverted(FEEDER_MOTOR_INVERTED).withNeutralMode(NeutralModeValue.Brake);
        feederMotorConfig.CurrentLimits.withStatorCurrentLimit(FEEDER_CURRENT_LIMIT).withStatorCurrentLimitEnable(true);
        feederMotor.getConfigurator().apply(feederMotorConfig);
    }

    public Command feedInCommand(){
        return new RunCommand(() -> feederMotor.setVoltage(SPIN_VOLTAGES.FORWARD.value), this);
    }

    public Command feedOutCommand(){
        return new RunCommand(() -> feederMotor.setVoltage(SPIN_VOLTAGES.BACKWARD.value), this);
    }

    public Command feedStopCommand(){
        return new RunCommand(() -> feederMotor.setVoltage(0.0), this);
    }

    public Command feedVoltageCommand(DoubleSupplier voltage){
        return new RunCommand(() -> feederMotor.setVoltage(voltage.getAsDouble()), this);
    }

}
