package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.Shooter.Constants.*;

import java.util.function.Supplier;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.techhounds.houndutil.houndlib.subsystems.BaseFlywheel;
import com.techhounds.houndutil.houndlog.annotations.Log;

import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Shooter extends SubsystemBase implements BaseFlywheel{

    public static final class Constants{
        public static final int SHOOTER_ID_LEFT = 0;
        public static final int SHOOTER_ID_RIGHT = 1;

        
        public static final InvertedValue SHOOTER_INVERSION = InvertedValue.Clockwise_Positive;

        public static final double SENSOR_TO_MECHANSIM_RATIO = 0.0;

        public static final Current SHOOTER_CURRENT_LIMIT = Amps.of(30);

        public static final double kS = 0.0;
        public static final double kV = 0.0;
        public static final double kA = 0.0;
        public static final double kP = 0.0;
        public static final double kI = 0.0;
        public static final double kD = 0.0;

        public static final AngularVelocity MAX_VELOCITY = RadiansPerSecond.of(0);

    }

    private TalonFX shooterLeftMotor;
    private TalonFX shooterRightMotor;

    private final VoltageOut voltageOut = new VoltageOut(0.0).withEnableFOC(true);

    
    private final StatusSignal<AngularVelocity> velocitySignal;
    private final StatusSignal<AngularAcceleration> accelerationSignal;
    private final StatusSignal<Voltage> voltageSignal;


    private final MotionMagicVelocityVoltage shooterControl = new MotionMagicVelocityVoltage(0).withEnableFOC(true);
    @Log
    private AngularVelocity currentGoalSpeed = RadiansPerSecond.of(0);
    
    public Shooter(){
        TalonFXConfiguration shooterMotorConfig = new TalonFXConfiguration();

        shooterMotorConfig.MotorOutput
        .withNeutralMode(NeutralModeValue.Coast)
        .withInverted(SHOOTER_INVERSION);

        shooterMotorConfig.Feedback.withSensorToMechanismRatio(SENSOR_TO_MECHANSIM_RATIO);


        if(RobotBase.isReal()){
            shooterMotorConfig.CurrentLimits
            .withStatorCurrentLimit(SHOOTER_CURRENT_LIMIT.in(Amps))
            .withStatorCurrentLimitEnable(true);
        }

        shooterMotorConfig.Slot0
        .withKS(kS).withKV(kV).withKA(kA)
        .withKP(kP).withKI(kI).withKD(kD);
        shooterMotorConfig.MotionMagic
        .withMotionMagicCruiseVelocity(MAX_VELOCITY)
        .withMotionMagicAcceleration(null);
        
        shooterMotorConfig.Slot0.StaticFeedforwardSign = StaticFeedforwardSignValue.UseVelocitySign;

        shooterLeftMotor = new TalonFX(SHOOTER_ID_LEFT,"canivore");
        shooterLeftMotor.getConfigurator().apply(shooterMotorConfig);
        
        
        shooterRightMotor = new TalonFX(SHOOTER_ID_RIGHT,"canivore");
        shooterRightMotor.getConfigurator().apply(shooterMotorConfig);


        shooterRightMotor.setControl(new Follower(SHOOTER_ID_LEFT, MotorAlignmentValue.Aligned));

        velocitySignal = shooterLeftMotor.getVelocity();
        accelerationSignal = shooterLeftMotor.getAcceleration();
        voltageSignal = shooterLeftMotor.getMotorVoltage();


    }
    @Override
    public AngularVelocity getVelocity() {
        return velocitySignal.getValue();
    }
    @Override
    public void setVoltage(Voltage voltage) {
        shooterLeftMotor.setControl(voltageOut.withOutput(voltage));
    }
    @Override
    public Command spinAtVelocityCommand(Supplier<AngularVelocity> goalVelocitySupplier) {
        return run(() ->{
            currentGoalSpeed = goalVelocitySupplier.get();
            shooterLeftMotor.setControl(shooterControl.withVelocity(goalVelocitySupplier.get()));
        }
        );
    }
    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return run(()->shooterLeftMotor.set(speed.get()));
    }
    @Override
    public Command coastMotorsCommand() {
        return Commands.none();
    }

    
}
