package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.KilogramSquareMeters;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecondPerSecond;
import static frc.robot.subsystems.Shooter.Constants.SHOOTER_CURRENT_LIMIT;
import static frc.robot.subsystems.Shooter.Constants.SHOOTER_ID_LEFT;
import static frc.robot.subsystems.Shooter.Constants.SHOOTER_ID_RIGHT;
import static frc.robot.subsystems.Shooter.Constants.SHOOTER_INVERSION;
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
import edu.wpi.first.wpilibj2.command.SubsystemBase;

@LoggedObject
public class Shooter extends SubsystemBase implements BaseFlywheel{

    public static final class Constants{
        
        public static final int SHOOTER_ID_LEFT = 0; // FIXME rename LEFT_CAN_ID
        public static final int SHOOTER_ID_RIGHT = 1; // FIXME rename RIGHT_CAN_ID

        
        public static final InvertedValue SHOOTER_INVERSION = InvertedValue.Clockwise_Positive; // FIXME inversion

        public static final double ENCODER_ROTATIONS_TO_RADIANS = 2.5;

        public static final Current SHOOTER_CURRENT_LIMIT = Amps.of(30); // FIXME rename CURRENT_LIMIT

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
    private TalonFX shooterLeftMotor; // FIXME leftMotor
    @Log
    private TalonFX shooterRightMotor; // FIXME rightMotor
    private TalonFXSimState shooterSimStateLeft;
    private TalonFXSimState shooterSimStateRight;

    private final VoltageOut voltageOut = new VoltageOut(0.0).withEnableFOC(true); // FIXME rename voltageRequest

    
    private final StatusSignal<AngularVelocity> velocitySignal;
    private final StatusSignal<AngularAcceleration> accelerationSignal;
    private final StatusSignal<Voltage> voltageSignal;

    private final MotionMagicVelocityVoltage shooterControl = new MotionMagicVelocityVoltage(0).withEnableFOC(true); // FIXME rename velocityRequest
    
    @Log
    private AngularVelocity currentGoalSpeed = RadiansPerSecond.of(0);
    private FlywheelSim shooterSim;
    @Log 
    private double simSpeed = 0.0;

    public Shooter(){
        TalonFXConfiguration shooterMotorConfig = new TalonFXConfiguration();

        shooterMotorConfig.MotorOutput
        .withNeutralMode(NeutralModeValue.Coast)
        .withInverted(SHOOTER_INVERSION);

        shooterMotorConfig.Feedback.withSensorToMechanismRatio(Constants.ENCODER_ROTATIONS_TO_RADIANS);

        shooterMotorConfig.CurrentLimits
            .withStatorCurrentLimit(SHOOTER_CURRENT_LIMIT.in(Amps))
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

        shooterLeftMotor = new TalonFX(SHOOTER_ID_LEFT,"canivore"); // FIXME please make CAN_BUS a constant
        shooterLeftMotor.getConfigurator().apply(shooterMotorConfig);
        
        
        shooterRightMotor = new TalonFX(SHOOTER_ID_RIGHT,"canivore"); // FIXME please make CAN_BUS a constant
        shooterRightMotor.getConfigurator().apply(shooterMotorConfig);

        shooterRightMotor.setControl(new Follower(SHOOTER_ID_LEFT, MotorAlignmentValue.Opposed));

        shooterSimStateLeft = new TalonFXSimState(shooterLeftMotor);
        shooterSimStateRight = new TalonFXSimState(shooterRightMotor);

        velocitySignal = shooterLeftMotor.getVelocity();
        accelerationSignal = shooterLeftMotor.getAcceleration();
        voltageSignal = shooterLeftMotor.getMotorVoltage();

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
        return Commands.none(); // FIXME please implement this m8
    }

    @Override
    public void simulationPeriodic() {
        // set the input (the voltage of the motor)
        shooterSim.setInputVoltage(shooterLeftMotor.getMotorVoltage().getValueAsDouble());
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