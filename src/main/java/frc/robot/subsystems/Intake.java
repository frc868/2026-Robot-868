package frc.robot.subsystems;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Velocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Intake.Constants.POSITIONS;
import edu.wpi.first.wpilibj2.command.RunCommand;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.Intake.Constants.*;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.techhounds.houndutil.houndlib.subsystems.BaseLinearMechanism; 
import com.techhounds.houndutil.houndlib.subsystems.BaseIntake;
import com.ctre.phoenix6.controls.VoltageOut; 
 // FIXME remove unused imports

public class Intake extends SubsystemBase implements BaseIntake, BaseLinearMechanism<POSITIONS>{
    public static final class Constants {
        public static enum POSITIONS { 
            EXTENDED(Meters.of(0.3)),  // 30cm extended
            RETRACTED(Meters.of(0.0)); // Fully retracted

            public final Distance value;

            private POSITIONS(Distance value){
                this.value = value;
            }

            public Distance getValue(){
                return value;
            }
        }

        public static final int ROLLER_CAN_ID = 15; 
        public static final int LEFT_CAN_ID = 16; 
        public static final int RIGHT_CAN_ID = 17; 

        public static final Current ROLLER_CURRENT_LIMIT = Amps.of(30); 
        public static final Current LEFT_CURRENT_LIMIT = Amps.of(30); 
        public static final Current RIGHT_CURRENT_LIMIT = Amps.of(30); 
        public static final double STALL_VELOCITY = 10;

        public static final InvertedValue ROLLER_INVERSION = InvertedValue.Clockwise_Positive; 
        public static final InvertedValue LEFT_INVERSION = InvertedValue.CounterClockwise_Positive; 
        public static final InvertedValue RIGHT_INVERSION = InvertedValue.Clockwise_Positive; 

        public static final double ENCODER_ROTATIONS_TO_RADIANS = 0.01; // 100:1 gear ratio for linear actuator 
        public static final DCMotor GEAR_BOX = DCMotor.getKrakenX44(1);

        public static final double kS = 0.1;// Feedforward gain for overcoming static friction
        public static final double kV = 2.0;// Feedforward gain for maintaining velocity
        public static final double kG = 0.0; //TODO needs value
        public static final double kA = 0.2;// Feedforward gain for maintaining acceleration
        public static final double kP = 8.0;// Proportional gain for PID control
        public static final double kI = 0.0;// Integral gain for PID control
        public static final double kD = 0.0;// Derivative gain for PID control

        public static final LinearVelocity MAX_VELOCITY = MetersPerSecond.of(0.5);
        public static final LinearAcceleration MAX_ACCELERATION = MetersPerSecondPerSecond.of(0.5);

        public static final Distance POSITION_TOLERANCE = Meters.of(0.01); // 1cm tolerance

    }

    // Motor controllers
    private final TalonFX rollerMotor; 
    private final TalonFX leftMotor; 
    private final TalonFX rightMotor; 
    
    // PID controllers for independent linear actuator control
    private final PIDController leftLinearPID; // FIXME do not use WPILib PID or Feedforward, but rather use MotionMagic
    private final PIDController rightLinearPID; // FIXME do not use WPILib PID or Feedforward, but rather use MotionMagic
    
    // Feedforward controller
    private final SimpleMotorFeedforward feedforward; // FIXME do not use WPILib PID or Feedforward, but rather use MotionMagic
    
    // Goal position tracking
    private Distance currentGoal;

    //VoltageOut variable
    private VoltageOut voltageRequest = new VoltageOut(0);

    public Intake() {
        // Initialize motor controllers
        rollerMotor = new TalonFX(ROLLER_CAN_ID);
        leftMotor = new TalonFX(LEFT_CAN_ID);
        rightMotor = new TalonFX(RIGHT_CAN_ID);
        
        // Configure motors
       //Intake motor config

        TalonFXConfiguration intakeConfig = new TalonFXConfiguration();
        intakeConfig.CurrentLimits.SupplyCurrentLimit = ROLLER_CURRENT_LIMIT.in(Amps);
        intakeConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        intakeConfig.MotorOutput.Inverted = ROLLER_INVERSION;
        intakeConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        rollerMotor.getConfigurator().apply(intakeConfig);

        //Left motor config using MotionMagic

        var leftLinearConfig = new TalonFXConfiguration();
        var slot0Configs = leftLinearConfig.Slot0;
        slot0Configs.kP = kP;
        slot0Configs.kI = kI;
        slot0Configs.kD = kD;
        slot0Configs.kS = kS;
        slot0Configs.kV = kV;
        slot0Configs.kA = kA;
        slot0Configs.kG = kG;
        slot0Configs.StaticFeedforwardSign = StaticFeedforwardSignValue.UseVelocitySign;

        var motionMagicConfigs = leftLinearConfig.MotionMagic;
        motionMagicConfigs.MotionMagicCruiseVelocity = 0; //TODO
        motionMagicConfigs.MotionMagicAcceleration = 0; //TODO
        motionMagicConfigs.MotionMagicJerk = 0; //TODO

        leftLinearConfig.CurrentLimits.SupplyCurrentLimit = LEFT_CURRENT_LIMIT.in(Amps);
        leftLinearConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        leftLinearConfig.MotorOutput.Inverted = LEFT_INVERSION;
        leftLinearConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        leftMotor.getConfigurator().apply(leftLinearConfig);
        
        //Right motor config
        rightMotor.setControl(new Follower(LEFT_CAN_ID, MotorAlignmentValue.Opposed));
        
        // Start at retracted position
        currentGoal = POSITIONS.RETRACTED.value;
    }


    @Override
    public Distance getPosition(){
        // Average the position from both linear actuator motors to account for any slight differences
        double leftRotations = leftMotor.getRotorPosition().getValueAsDouble();
        double rightRotations = rightMotor.getRotorPosition().getValueAsDouble();
        
        // Convert rotations to linear distance using gear ratio
        double leftPosition = leftRotations * ENCODER_ROTATIONS_TO_RADIANS;
        double rightPosition = rightRotations * ENCODER_ROTATIONS_TO_RADIANS;
        
        // Average the positions for better accuracy
        double avgPosition = (leftPosition + rightPosition) / 2.0;
        
        return Meters.of(avgPosition);
    }

    @Override
    public void resetPosition() {
        // Reset both linear motor encoders to zero (typically done at a known hard stop
        
        leftMotor.setPosition(POSITIONS.RETRACTED.getValue().in(Units.Meters)); 
        rightMotor.setPosition(POSITIONS.RETRACTED.getValue().in(Units.Meters));
        
        // Reset PID controllers to prevent integral windup
        leftLinearPID.reset();
        rightLinearPID.reset();
        
        // Set goal to retracted position after reset
        currentGoal = POSITIONS.RETRACTED.value;
    }

    @Override
    public void setVoltage(Voltage voltage) {
        // Clamp voltage between -12V and 12V for safety
        double voltageValue = Math.max(-12.0, Math.min(12.0, voltage.in(Volts)));
        
        // Apply voltage to both linear actuator motors
        leftMotor.setControl(voltageRequest.withOutput(voltageValue));
        rightMotor.setControl(voltageRequest.withOutput(voltageValue));
    }
    
    /**
     * Sets independent voltages to each linear motor (for PID control)
     */
    private void setLinearMotorVoltages(double leftVoltage, double rightVoltage) {
        // Clamp voltages for safety
        leftVoltage = Math.max(-12.0, Math.min(12.0, leftVoltage));
        rightVoltage = Math.max(-12.0, Math.min(12.0, rightVoltage));
        
        leftMotor.setVoltage(leftVoltage);
        rightMotor.setVoltage(rightVoltage);
    }
    
    /**
     * Checks if the mechanism is at the target position within tolerance
     */
    private boolean atPosition(Distance targetPosition) {
        Distance currentPosition = getPosition();
        Distance error = Meters.of(Math.abs(currentPosition.in(Meters) - targetPosition.in(Meters)));
        return error.lt(POSITION_TOLERANCE);
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        return new RunCommand(() -> {
            // Get current positions for each motor
            double leftPosition = leftMotor.getRotorPosition().getValueAsDouble() * ENCODER_ROTATIONS_TO_RADIANS;
            double rightPosition = rightMotor.getRotorPosition().getValueAsDouble() * ENCODER_ROTATIONS_TO_RADIANS;
            
            double targetPosition = currentGoal.in(Meters);



            
            // Calculate PID outputs independently for each motor to prevent misalignment
            double leftPIDOutput = leftLinearPID.calculate(leftPosition, targetPosition);
            double rightPIDOutput = rightLinearPID.calculate(rightPosition, targetPosition);
            
            // Calculate feedforward based on desired velocity (simplified for position control)
            double avgPosition = (leftPosition + rightPosition) / 2.0;
            double positionError = targetPosition - avgPosition;
            
            // Simple velocity estimation for feedforward (could be improved with profiled PID)
            double desiredVelocity = Math.signum(positionError) * Math.min(MAX_VELOCITY.in(MetersPerSecond), 
                                                                         Math.abs(positionError) * 2.0);
            double feedforwardOutput = feedforward.calculate(desiredVelocity);
            
            // Combine PID and feedforward outputs
            double leftVoltage = leftPIDOutput + feedforwardOutput;
            double rightVoltage = rightPIDOutput + feedforwardOutput;

            // create a velocity closed-loop request, voltage output, slot 0 configs
            final VelocityVoltage voltageRequest = new VelocityVoltage(0).withSlot(0);

            // set velocity to 8 rps, add 0.5 V to overcome gravity
            leftMotor.setControl(voltageRequest.withVelocity(leftVoltage).withFeedForward(0.5));
            
        }, this);
    }

    @Override
    public Command moveToPositionCommand(Supplier<POSITIONS> goalPositionSupplier) {
        return new RunCommand(() -> {
            // Update goal position from supplier
            currentGoal = goalPositionSupplier.get().value;
        }, this)
        .andThen(moveToCurrentGoalCommand())
        .until(() -> atPosition(currentGoal));
    }

    public boolean stallChecker(){
        return (((leftMotor.getStatorCurrent()).getValueAsDouble()>(Constants.LEFT_CURRENT_LIMIT.in(Amps)))&&((leftMotor.getVelocity()).getValueAsDouble())<Constants.STALL_VELOCITY);
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Distance> goalPositionSupplier) {
        return new RunCommand(() -> {
            // Update goal position from supplier
            currentGoal = goalPositionSupplier.get();
        }, this)
        .andThen(moveToCurrentGoalCommand())
        .until(() -> atPosition(currentGoal));
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Distance> delta) {
        return new RunCommand(() -> {
            // Calculate new position = current position + delta
            Distance currentPosition = getPosition();
            currentGoal = Meters.of(currentPosition.in(Meters) + delta.get().in(Meters));
        }, this)
        .andThen(moveToCurrentGoalCommand())
        .until(() -> atPosition(currentGoal));
    }

    @Override
    public Command holdCurrentPositionCommand() {
        return runOnce(() -> {
            // Set goal to current position
            currentGoal = getPosition();
        }).andThen(moveToCurrentGoalCommand());
    }

    @Override
    public Command resetPositionCommand() {
        return runOnce(() -> {
            resetPosition();
        });
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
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
        return new RunCommand(() -> {
            // Set motors to coast mode and stop applying voltage
            leftMotor.setNeutralMode(NeutralModeValue.Coast);
            rightMotor.setNeutralMode(NeutralModeValue.Coast);
            setVoltage(Volts.of(0));
        }, this)
        .finallyDo(() -> {
            // Restore brake mode when command ends
            leftMotor.setNeutralMode(NeutralModeValue.Brake);
            rightMotor.setNeutralMode(NeutralModeValue.Brake);
        })
        .withInterruptBehavior(Command.InterruptionBehavior.kCancelIncoming);
    }
    
    /**
     * Convenience method to move to extended position
     */
    public Command extendCommand() {
        return moveToPositionCommand(() -> POSITIONS.EXTENDED);
    }
    
    /**
     * Convenience method to move to retracted position  
     */
    public Command retractCommand() {
        return moveToPositionCommand(() -> POSITIONS.RETRACTED);
    }
    
    /**
     * Command to run the intake motor
     */
    public Command runIntakeCommand(DoubleSupplier speed) {
        return new RunCommand(() -> {
            double intakeSpeed = speed.getAsDouble();
            // Clamp speed and apply to intake motor
            intakeSpeed = Math.max(-1.0, Math.min(1.0, intakeSpeed));
            rollerMotor.setVoltage(intakeSpeed * 12.0);
        }, this);
    }

    @Override
    public Command runRollersCommand() {
        // TODO Auto-generated method stub
        
        throw new UnsupportedOperationException("Unimplemented method 'runRollersCommand'");
    }

    @Override
    public Command reverseRollersCommand() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'reverseRollersCommand'");
    }  
}

// FIXME please generally add javadocs to every class, method, and variable EXCEPT those overriden from houndutil

// FIXME before submitting your PR please right click and select "Format Document"