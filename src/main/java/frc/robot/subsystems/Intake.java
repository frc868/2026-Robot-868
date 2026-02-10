package frc.robot.subsystems;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Velocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Intake.Constants.INTAKE_POSITIONS;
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
import com.techhounds.houndutil.houndlog.annotations.LoggedObject; // FIXME remove unused imports

public class Intake extends SubsystemBase implements BaseLinearMechanism<INTAKE_POSITIONS>{ // FIXME should also extend BaseIntake
    public static final class Constants {
        public static enum INTAKE_POSITIONS{ // FIXME rename POSITIONS
            EXTENDED(Meters.of(0.3)),  // 30cm extended
            RETRACTED(Meters.of(0.0)); // Fully retracted

            public final Distance value;

            private INTAKE_POSITIONS(Distance value){
                this.value = value;
            }
        }

        public static final int INTAKE_MOTOR_ID = 15; // FIXME rename ROLLER_CAN_ID
        public static final int LEFT_LINEAR_MOTOR_ID = 16; // FIXME rename LEFT_CAN_ID
        public static final int RIGHT_LINEAR_MOTOR_ID = 17; // FIXME rename RIGHT_CAN_ID

        public static final Current INTAKE_CURRENT_LIMIT = Amps.of(30); // FIXME rename ROLLER_CURRENT_LIMIT
        public static final Current LEFT_LINEAR_CURRENT_LIMIT = Amps.of(30); // FIXME rename LEFT_CURRENT_LIMIT
        public static final Current RIGHT_LINEAR_CURRENT_LIMIT = Amps.of(30); // FIXME rename RIGHT_CURRENT_LIMIT

        public static final InvertedValue INTAKE_MOTOR_INVERTED = InvertedValue.Clockwise_Positive; // FIXME rename ROLLER_INVERSION
        public static final InvertedValue LEFT_LINEAR_MOTOR_INVERTED = InvertedValue.CounterClockwise_Positive; // FIXME rename LEFT_INVERSION
        public static final InvertedValue RIGHT_LINEAR_MOTOR_INVERTED = InvertedValue.Clockwise_Positive; // FIXME rename RIGHT_INVERSION

        public static final double MOTOR_TO_MECHANISM_RATIO = 0.01; // 100:1 gear ratio for linear actuator // FIXME rename ENCODER_ROTATIONS_TO_RADIANS
        public static final DCMotor GEAR_BOX = DCMotor.getKrakenX44(1);

        public static final double kS = 0.1;// Feedforward gain for overcoming static friction
        public static final double kV = 2.0;// Feedforward gain for maintaining velocity
        // FIXME you will likely need a kG too because the intake is not parallel to the ground
        public static final double kA = 0.2;// Feedforward gain for maintaining acceleration
        public static final double kP = 8.0;// Proportional gain for PID control
        public static final double kI = 0.0;// Integral gain for PID control
        public static final double kD = 0.0;// Derivative gain for PID control

        public static final LinearVelocity MAX_VELOCITY = MetersPerSecond.of(0.5);
        public static final LinearAcceleration MAX_ACCELERATION = MetersPerSecondPerSecond.of(0.5);

        public static final Distance POSITION_TOLERANCE = Meters.of(0.01); // 1cm tolerance

    }

    // Motor controllers
    private final TalonFX intakeMotor; // FIXME rename rollerMotor
    private final TalonFX leftLinearMotor; // FIXME rename leftMotor
    private final TalonFX rightLinearMotor; // FIXME rename rightMotor
    
    // PID controllers for independent linear actuator control
    private final PIDController leftLinearPID; // FIXME do not use WPILib PID or Feedforward, but rather use MotionMagic
    private final PIDController rightLinearPID; // FIXME do not use WPILib PID or Feedforward, but rather use MotionMagic
    
    // Feedforward controller
    private final SimpleMotorFeedforward feedforward; // FIXME do not use WPILib PID or Feedforward, but rather use MotionMagic
    
    // Goal position tracking
    private Distance currentGoal;

    public Intake() {
        // Initialize motor controllers
        intakeMotor = new TalonFX(INTAKE_MOTOR_ID);
        leftLinearMotor = new TalonFX(LEFT_LINEAR_MOTOR_ID);
        rightLinearMotor = new TalonFX(RIGHT_LINEAR_MOTOR_ID);
        
        // Configure motors
        configureMotors();
        
        // Initialize PID controllers with independent tuning for each actuator
        leftLinearPID = new PIDController(kP, kI, kD);
        rightLinearPID = new PIDController(kP, kI, kD);
        
        // Initialize feedforward
        feedforward = new SimpleMotorFeedforward(kS, kV, kA);
        
        // Start at retracted position
        currentGoal = INTAKE_POSITIONS.RETRACTED.value;
    }
    
    private void configureMotors() { // FIXME please configure motors in the constructor instead and delete this method
        // Configure intake motor
        TalonFXConfiguration intakeConfig = new TalonFXConfiguration();
        intakeConfig.CurrentLimits.SupplyCurrentLimit = INTAKE_CURRENT_LIMIT.in(Amps);
        intakeConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        intakeConfig.MotorOutput.Inverted = INTAKE_MOTOR_INVERTED;
        intakeConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        intakeMotor.getConfigurator().apply(intakeConfig);
        
        // Configure left linear motor
        TalonFXConfiguration leftLinearConfig = new TalonFXConfiguration();
        leftLinearConfig.CurrentLimits.SupplyCurrentLimit = LEFT_LINEAR_CURRENT_LIMIT.in(Amps);
        leftLinearConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        leftLinearConfig.MotorOutput.Inverted = LEFT_LINEAR_MOTOR_INVERTED;
        leftLinearConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        leftLinearMotor.getConfigurator().apply(leftLinearConfig);
        
        // Configure right linear motor
        TalonFXConfiguration rightLinearConfig = new TalonFXConfiguration();
        rightLinearConfig.CurrentLimits.SupplyCurrentLimit = RIGHT_LINEAR_CURRENT_LIMIT.in(Amps);
        rightLinearConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        rightLinearConfig.MotorOutput.Inverted = RIGHT_LINEAR_MOTOR_INVERTED;
        rightLinearConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        rightLinearMotor.getConfigurator().apply(rightLinearConfig);
    }

    @Override
    public Distance getPosition(){
        // Average the position from both linear actuator motors to account for any slight differences
        double leftRotations = leftLinearMotor.getRotorPosition().getValueAsDouble();
        double rightRotations = rightLinearMotor.getRotorPosition().getValueAsDouble();
        
        // Convert rotations to linear distance using gear ratio
        double leftPosition = leftRotations * MOTOR_TO_MECHANISM_RATIO;
        double rightPosition = rightRotations * MOTOR_TO_MECHANISM_RATIO;
        
        // Average the positions for better accuracy
        double avgPosition = (leftPosition + rightPosition) / 2.0;
        
        return Meters.of(avgPosition);
    }

    @Override
    public void resetPosition() {
        // Reset both linear motor encoders to zero (typically done at a known hard stop)
        leftLinearMotor.setPosition(0); // FIXME the ZERO position should be set in the enum in constants
        rightLinearMotor.setPosition(0);
        
        // Reset PID controllers to prevent integral windup
        leftLinearPID.reset();
        rightLinearPID.reset();
        
        // Set goal to retracted position after reset
        currentGoal = INTAKE_POSITIONS.RETRACTED.value;
    }

    @Override
    public void setVoltage(Voltage voltage) {
        // Clamp voltage between -12V and 12V for safety
        double voltageValue = Math.max(-12.0, Math.min(12.0, voltage.in(Volts)));
        
        // Apply voltage to both linear actuator motors
        leftLinearMotor.setVoltage(voltageValue); // FIXME use a VoltageOut instead of .setVoltage
        rightLinearMotor.setVoltage(voltageValue);
    }
    
    /**
     * Sets independent voltages to each linear motor (for PID control)
     */
    private void setLinearMotorVoltages(double leftVoltage, double rightVoltage) { // FIXME please use houndutil's implemented setVoltage method
        // Clamp voltages for safety
        leftVoltage = Math.max(-12.0, Math.min(12.0, leftVoltage));
        rightVoltage = Math.max(-12.0, Math.min(12.0, rightVoltage));
        
        leftLinearMotor.setVoltage(leftVoltage);
        rightLinearMotor.setVoltage(rightVoltage);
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
            double leftPosition = leftLinearMotor.getRotorPosition().getValueAsDouble() * MOTOR_TO_MECHANISM_RATIO;
            double rightPosition = rightLinearMotor.getRotorPosition().getValueAsDouble() * MOTOR_TO_MECHANISM_RATIO;
            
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
            
            // Apply voltages to motors
            setLinearMotorVoltages(leftVoltage, rightVoltage);
            
        }, this);
    }

    @Override
    public Command moveToPositionCommand(Supplier<INTAKE_POSITIONS> goalPositionSupplier) {
        return new RunCommand(() -> {
            // Update goal position from supplier
            currentGoal = goalPositionSupplier.get().value;
        }, this)
        .andThen(moveToCurrentGoalCommand())
        .until(() -> atPosition(currentGoal));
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
            leftLinearMotor.setNeutralMode(NeutralModeValue.Coast);
            rightLinearMotor.setNeutralMode(NeutralModeValue.Coast);
            setVoltage(Volts.of(0));
        }, this)
        .finallyDo(() -> {
            // Restore brake mode when command ends
            leftLinearMotor.setNeutralMode(NeutralModeValue.Brake);
            rightLinearMotor.setNeutralMode(NeutralModeValue.Brake);
        })
        .withInterruptBehavior(Command.InterruptionBehavior.kCancelIncoming);
    }
    
    /**
     * Convenience method to move to extended position
     */
    public Command extendCommand() {
        return moveToPositionCommand(() -> INTAKE_POSITIONS.EXTENDED);
    }
    
    /**
     * Convenience method to move to retracted position  
     */
    public Command retractCommand() {
        return moveToPositionCommand(() -> INTAKE_POSITIONS.RETRACTED);
    }
    
    /**
     * Command to run the intake motor
     */
    public Command runIntakeCommand(DoubleSupplier speed) {
        return new RunCommand(() -> {
            double intakeSpeed = speed.getAsDouble();
            // Clamp speed and apply to intake motor
            intakeSpeed = Math.max(-1.0, Math.min(1.0, intakeSpeed));
            intakeMotor.setVoltage(intakeSpeed * 12.0);
        }, this);
    }
}

// FIXME please generally add javadocs to every class, method, and variable EXCEPT those overriden from houndutil

// FIXME before submitting your PR please right click and select "Format Document"