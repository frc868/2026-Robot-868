package frc.robot.subsystems;

import java.util.function.Supplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.subsystems.BaseFlywheel;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.motorcontrol.Talon; // FIXME remove unused imports
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import frc.robot.subsystems.Spindex.Constants.FeedForward;
import frc.robot.subsystems.Spindex.Constants.PID;


public class Spindex extends SubsystemBase implements BaseFlywheel {
    public static final class Constants {
        public static final double CURRENT_LIMIT = 40; // FIXME should be Current, not double
        public static final boolean STATOR_CURRENT_LIMIT_ENABLED = true; // FIXME shouldn't be a constant and should simply be set to true in config
        public static final double GEAR_RATIO = 1.0;
        public static final double INPUT_TO_RADIANS = GEAR_RATIO * 2 * Math.PI; // FIXME rename ENCODER_ROTATIONS_TO_RADIANS
        public static final InvertedValue MOTOR_INVERSION = InvertedValue.Clockwise_Positive; // FIXME rename INVERSION
        public static final double TOLERANCE = 0.0; // FIXME should be AngularVelocity, not double
        public static final int CANID = 0; // FIXME rename CAN_ID

        public static final class PID { // FIXME please put motion control gains in constants rather than in their own subclass
            public static final double kP = 0.0; // TODO
            public static final double kI = 0.0; // TODO
            public static final double kD = 0.0; // TODO
        }

        public static final class FeedForward {
            public static final double kG = 0.0; // TODO
            public static final double kS = 0.0; // TODO
            public static final double kV = 0.0; // TODO
            public static final double kA = 0.0; // TODO
        }

    }

    private final TalonFX spindexMotor; // FIXME rename to motor
    private final TalonFXConfiguration spindexConfig; // FIXME rename motorConfig
    private final MotionMagicVelocityVoltage motionMagicVelocityVoltage = new MotionMagicVelocityVoltage(0).withEnableFOC(true); // FIXME rename velocityRequest
    private final VoltageOut voltageOut = new VoltageOut(0).withEnableFOC(true); // FIXME rename voltageRequest

    public Spindex(){
        spindexMotor = new TalonFX(Constants.CANID);
        spindexConfig = new TalonFXConfiguration();
        spindexConfig.CurrentLimits
            .withStatorCurrentLimit(Constants.CURRENT_LIMIT)
            .withStatorCurrentLimitEnable(Constants.STATOR_CURRENT_LIMIT_ENABLED);
        spindexConfig.MotorOutput
            .withInverted(Constants.MOTOR_INVERSION);
        spindexConfig.Feedback.withSensorToMechanismRatio(Constants.INPUT_TO_RADIANS);

        spindexConfig.Slot0
            .withKP(PID.kP)
            .withKI(PID.kI)
            .withKD(PID.kD)
            .withKG(FeedForward.kG)
            .withKS(FeedForward.kS)
            .withKV(FeedForward.kV)
            .withKA(FeedForward.kA);

        spindexMotor.getConfigurator().apply(spindexConfig);
    }
    
    @Override // FIXME update houndutil and fix this method's return type
    public double getVelocity() {
        return spindexMotor.getVelocity().getValueAsDouble();
    }

    @Override // FIXME update houndutil and fix this method's parameter
    public void setVoltage(double voltage) {
        spindexMotor.setControl(
            voltageOut.withOutput(MathUtil.clamp(voltage, -12, 12))
        );
    }

    @Override // FIXME update houndutil and fix this method's parameter
    public Command spinAtVelocityCommand(Supplier<Double> goalVelocitySupplier) {
        return this.run(()->{
            spindexMotor.setControl(
                motionMagicVelocityVoltage.withVelocity(goalVelocitySupplier.get())
            );
        }).withName("Spindex.spinAtVelocityCommand"); // FIXME spindex lowercase
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return this.run(()->{setVoltage(speed.get()/12.0);})
        .withName("Spindex.setOverridenSpeedCommand"); // FIXME spindex lowercase
    }

    @Override
    public Command coastMotorsCommand() { // FIXME you don't need a config, just use motor.setNeutralMode()
        TalonFXConfiguration newConfig = spindexConfig.clone();
        newConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        return this.runOnce(()->{ // FIXME you shouldn't need 'this' here
            spindexMotor.getConfigurator().refresh(newConfig);
            spindexMotor.getConfigurator().apply(newConfig);
        }).andThen(this.run(()->setVoltage(0)).repeatedly()).
        withInterruptBehavior(InterruptionBehavior.kCancelIncoming)
        .withName("Spindex.coastMotorsCommand"); // FIXME spindex lowercase
    }

}

// FIXME please generally add javadocs to every class, method, and variable EXCEPT those overriden from houndutil

// FIXME before submitting your PR please right click and select "Format Document"