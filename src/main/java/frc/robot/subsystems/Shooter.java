package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.KilogramSquareMeters;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecondPerSecond;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.Shooter.Constants.CAN_BUS;
import static frc.robot.subsystems.Shooter.Constants.CURRENT_LIMIT;
import static frc.robot.subsystems.Shooter.Constants.LEFT_CAN_ID;
import static frc.robot.subsystems.Shooter.Constants.RIGHT_CAN_ID;
import static frc.robot.subsystems.Shooter.Constants.INVERSION;
import static frc.robot.subsystems.Shooter.Constants.kA;
import static frc.robot.subsystems.Shooter.Constants.kD;
import static frc.robot.subsystems.Shooter.Constants.kI;
import static frc.robot.subsystems.Shooter.Constants.kP;
import static frc.robot.subsystems.Shooter.Constants.kS;
import static frc.robot.subsystems.Shooter.Constants.kV;

import java.util.function.Supplier;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.ctre.phoenix6.sim.TalonFXSimState;
import com.techhounds.houndutil.houndlib.subsystems.BaseFlywheel;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.MomentOfInertia;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

@LoggedObject
public class Shooter extends SubsystemBase implements BaseFlywheel{

    public static final class Constants{
        
        public static final int LEFT_CAN_ID = 0;
        public static final int RIGHT_CAN_ID = 1;
        public static final String CAN_BUS = "canivore";

        
        public static final InvertedValue INVERSION = InvertedValue.Clockwise_Positive;

        public static final double ENCODER_ROTATIONS_TO_RADIANS = 2.5;

        public static final Current CURRENT_LIMIT = Amps.of(30);

        public static final DCMotor GEAR_BOX = DCMotor.getKrakenX60Foc(2);
        public static final MomentOfInertia MOMENT_OF_INERTIA = KilogramSquareMeters.of(0.005);


        public static final double kS = 0.2; // TODO
        public static final double kV = 0.12; // TODO
        public static final double kA = 0.01; // TODO
        public static final double kP = 0.1; // TODO
        public static final double kI = 0.0; // TODO
        public static final double kD = 0.0; // TODO

        public static final AngularAcceleration MAX_ACCELERATION = RadiansPerSecondPerSecond.of(300);
        public static final double MAX_JERK = 300;


    }
    @Log
    private TalonFX leftMotor;
    @Log
    private TalonFX rightMotor;
    private TalonFXSimState shooterSimStateLeft;
    private TalonFXSimState shooterSimStateRight;

    private final VoltageOut voltageRequest = new VoltageOut(0.0).withEnableFOC(true); 

    
    private final StatusSignal<AngularVelocity> velocitySignal;
    private final StatusSignal<AngularAcceleration> accelerationSignal;
    private final StatusSignal<Voltage> voltageSignal;

    private final MotionMagicVelocityVoltage velocityRequest = new MotionMagicVelocityVoltage(0).withEnableFOC(true);
    
    @Log
    private AngularVelocity currentGoalSpeed = RadiansPerSecond.of(0);
    private FlywheelSim shooterSim;
    @Log 
    private double simSpeed = 0.0;

    public Shooter(){
        TalonFXConfiguration shooterMotorConfig = new TalonFXConfiguration();

        shooterMotorConfig.MotorOutput
        .withNeutralMode(NeutralModeValue.Coast)
        .withInverted(INVERSION);

        shooterMotorConfig.Feedback.withSensorToMechanismRatio(Constants.ENCODER_ROTATIONS_TO_RADIANS);

        shooterMotorConfig.CurrentLimits
            .withStatorCurrentLimit(CURRENT_LIMIT.in(Amps))
            .withStatorCurrentLimitEnable(true);
        
        if(RobotBase.isSimulation()){
            shooterMotorConfig.CurrentLimits
            .withStatorCurrentLimitEnable(false)
            .withSupplyCurrentLimitEnable(false);
        }

        shooterMotorConfig.Slot0
        .withKS(kS).withKV(kV).withKA(kA)
        .withKP(kP).withKI(kI).withKD(kD);
        shooterMotorConfig.MotionMagic
        .withMotionMagicAcceleration(Constants.MAX_ACCELERATION)
        .withMotionMagicJerk(Constants.MAX_JERK); 
        
        shooterMotorConfig.Slot0.StaticFeedforwardSign = StaticFeedforwardSignValue.UseVelocitySign;

        leftMotor = new TalonFX(LEFT_CAN_ID,CAN_BUS);
        leftMotor.getConfigurator().apply(shooterMotorConfig);
        
        
        rightMotor = new TalonFX(RIGHT_CAN_ID,CAN_BUS);
        rightMotor.getConfigurator().apply(shooterMotorConfig);

        rightMotor.setControl(new Follower(LEFT_CAN_ID, MotorAlignmentValue.Opposed));

        shooterSimStateLeft = new TalonFXSimState(leftMotor);
        shooterSimStateRight = new TalonFXSimState(rightMotor);

        velocitySignal = leftMotor.getVelocity();
        accelerationSignal = leftMotor.getAcceleration();
        voltageSignal = leftMotor.getMotorVoltage();

        shooterSim = new FlywheelSim(
            LinearSystemId.createFlywheelSystem(
                Constants.GEAR_BOX,
                Constants.MOMENT_OF_INERTIA.in(KilogramSquareMeters),
                Constants.ENCODER_ROTATIONS_TO_RADIANS),
            Constants.GEAR_BOX);
    }

    @Override
    public AngularVelocity getVelocity() {
        return velocitySignal.getValue();
    }
    @Override
    public void setVoltage(Voltage voltage) {
        leftMotor.setControl(voltageRequest.withOutput(voltage));
    }
    @Override
    public Command spinAtVelocityCommand(Supplier<AngularVelocity> goalVelocitySupplier) {
        return run(() ->{
            currentGoalSpeed = goalVelocitySupplier.get();
            leftMotor.setControl(velocityRequest.withVelocity(goalVelocitySupplier.get()));
        }
        );
    }
    
    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return run(()->leftMotor.set(speed.get()));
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

    @Override
    public void simulationPeriodic() {
        // set the input (the voltage of the motor)
        shooterSim.setInputVoltage(leftMotor.getMotorVoltage().getValueAsDouble());
        // update the sim
        shooterSim.update(0.020);
        simSpeed = shooterSim.getAngularVelocityRadPerSec();

        shooterSimStateLeft.setRotorVelocity(RadiansPerSecond.of(shooterSim.getAngularVelocityRadPerSec()*-Constants.ENCODER_ROTATIONS_TO_RADIANS));
        shooterSimStateRight.setRotorVelocity(RadiansPerSecond.of(shooterSim.getAngularVelocityRadPerSec()*-Constants.ENCODER_ROTATIONS_TO_RADIANS));
        shooterSimStateLeft.setRotorAcceleration(RadiansPerSecondPerSecond.of(shooterSim.getAngularAcceleration().in(RadiansPerSecondPerSecond)*-Constants.ENCODER_ROTATIONS_TO_RADIANS));
        shooterSimStateRight.setRotorAcceleration(RadiansPerSecondPerSecond.of(shooterSim.getAngularAcceleration().in(RadiansPerSecondPerSecond)*-Constants.ENCODER_ROTATIONS_TO_RADIANS));
    }

}

// FIXME please generally add javadocs to every class, method, and variable EXCEPT those overriden from houndutil

// FIXME before submitting your PR please right click and select "Format Document"