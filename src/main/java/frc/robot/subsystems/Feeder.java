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
import com.techhounds.houndutil.houndlog.annotations.LoggedObject; // FIXME remove unused imports

import java.util.function.DoubleSupplier; // FIXME remove unused imports

// FIXME add logged object
public class Feeder extends SubsystemBase { // FIXME should implement BaseIntake
    public static final class Constants {
        public static enum SPIN_VOLTAGES { // FIXME this enum can be removed
            FORWARD(8.0),
            BACKWARD(-8.0);

            public final double value;

            private SPIN_VOLTAGES(double value){
                this.value = value;
            }
        }


        public static final int FEEDER_MOTOR_ID = 18; // FIXME rename to CAN_ID
        public static final Current FEEDER_CURRENT_LIMIT = Amps.of(30); // Current limit for feeder motor
        // FIXME rename to CURRENT_LIMIT
        public static final InvertedValue FEEDER_MOTOR_INVERTED = InvertedValue.CounterClockwise_Positive; // Motor Direction
        // FIXME rename to INVERSION

        //public static final double MOTOR_TO_MECHANISM_RADIANS = 0;
        // FIXME this can be removed as this subsystem has no motion control
    }


    @Log
    private final TalonFX feederMotor = new TalonFX(FEEDER_MOTOR_ID); // FIXME please call the motor "motor" as there is only one in this subsystem

    private final TalonFXConfiguration feederMotorConfig = new TalonFXConfiguration(); // FIXME please call the config "motorConfig" as there is only one in this subsystem

    public Feeder(){
        // FIXME the config is not used outside of the constructor, so please define it without a access modifier here

        feederMotorConfig.MotorOutput.withInverted(FEEDER_MOTOR_INVERTED).withNeutralMode(NeutralModeValue.Brake);
        feederMotorConfig.CurrentLimits.withStatorCurrentLimit(FEEDER_CURRENT_LIMIT).withStatorCurrentLimitEnable(true);
        feederMotor.getConfigurator().apply(feederMotorConfig);
    }

    // FIXME once BaseIntake is implemented, please override the houndutil command
    public Command feedInCommand(){
        return new RunCommand(() -> feederMotor.setVoltage(SPIN_VOLTAGES.FORWARD.value), this); // FIXME please use .setControl(VoltageOut.withOutput()) instead AND be sure to enable FOC
    } // FIXME instead of using RunCommand, simply use return run(()- > {code})

    // FIXME once BaseIntake is implemented, please override the houndutil command
    public Command feedOutCommand(){
        return new RunCommand(() -> feederMotor.setVoltage(SPIN_VOLTAGES.BACKWARD.value), this); // FIXME please use .setControl(VoltageOut.withOutput()) instead AND be sure to enable FOC
    } // FIXME instead of using RunCommand, simply use return run(()- > {code})

    // FIXME once BaseIntake is implemented AND you've pulled the lastest houndutil version, please override the houndutil command
    public Command feedStopCommand(){
        return new RunCommand(() -> feederMotor.setVoltage(0.0), this); // FIXME please use .setControl(stopRequest) instead
    } // FIXME instead of using RunCommand, simply use return run(()- > {code})

    // FIXME this can be removed as there isn't a need for an arbitrary voltage
    public Command feedVoltageCommand(DoubleSupplier voltage){ 
        return new RunCommand(() -> feederMotor.setVoltage(voltage.getAsDouble()), this);
    } // FIXME instead of using RunCommand, simply use return run(()- > {code})

}

// FIXME please generally add javadocs to every class, method, and variable EXCEPT those overriden from houndutil

// FIXME before submitting your PR please right click and select "Format Document"