package frc.robot.subsystems;
import java.util.function.Supplier;

import com.techhounds.houndutil.houndlib.subsystems.BaseLinearMechanism;

import edu.wpi.first.wpilibj2.command.Command;

public class AutoClimb implements BaseLinearMechanism<AutoClimb.Constants.Positions>{
    public static class Constants{
        public enum Positions{

        }
    }

    @Override
    public double getPosition(){
        throw new UnsupportedOperationException("son im crine");
    }

    @Override
    public void resetPosition(){
        throw new UnsupportedOperationException("ts aint implemented");
    }

    @Override
    public void setVoltage(double voltage){
        throw new UnsupportedOperationException("what r u even doing");
    }

    @Override
    public Command moveToCurrentGoalCommand(){
        throw new UnsupportedOperationException("flowkenuinely bugging");
    }

    @Override
    public Command moveToPositionCommand(Supplier<Constants.Positions> goalPositionSupplier){
        throw new UnsupportedOperationException("sigma boy");
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Double> goalPositionSupplier){
        throw new UnsupportedOperationException("big 26");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Double> delta){
        throw new UnsupportedOperationException("pe playlist when the");
    }

    @Override
    public Command holdCurrentPositionCommand(){
        throw new UnsupportedOperationException("ok im too bored to change the other messages");
    }

    @Override
    public Command resetPositionCommand(){
        throw new UnsupportedOperationException("ts aint implemented");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed){
        throw new UnsupportedOperationException("ts aint implemented");
    }

    @Override
    public Command coastMotorsCommand(){
        throw new UnsupportedOperationException("ts aint implemented");
    }
    
}
