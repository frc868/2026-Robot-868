package frc.robot.subsystems;

import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.RunCommand;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.Intake.Constants.*;

import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.subsystems.BaseLinearMechanism;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import java.util.function.DoubleSupplier;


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
        throw new UnsupportedOperationException("Unimplemented method 'getPosition'");
        return Meters.of(0);
    }



    
    
}
