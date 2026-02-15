package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.KilogramSquareMeters;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecondPerSecond;
import static edu.wpi.first.units.Units.Volts;

import java.util.function.Supplier;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.sim.TalonFXSimState;
import com.techhounds.houndutil.houndlib.subsystems.BasePivot;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.MomentOfInertia;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

@LoggedObject
public class Turret extends SubsystemBase implements BasePivot<Turret.Constants.TURRET_POSITIONS> {

    public static final class Constants {
        public static final double GEAR_RATIO = 9.0; 

        public static enum TURRET_POSITIONS {
            MIN_POSITION(Radians.of(-1.5*Math.PI)),
            ZERO_POSITION(Radians.of(0)),
            MAX_POSITION(Radians.of(1.5*Math.PI));

            public final Angle value;

            private TURRET_POSITIONS(Angle value) {
                this.value = value;
            }

            public Angle getAngle() {
                return this.value;
            }
        }

        public static enum TURRET_PROFILE_PARAMS {
            SLOW(1.0, 1.0),
            MEDIUM(2.0, 2.0),
            FAST(4.0, 4.0);

            public final AngularVelocity velocity;
            public final AngularAcceleration acceleration;

            private TURRET_PROFILE_PARAMS(double velocity, double acceleration) {
                this.velocity = RadiansPerSecond.of(velocity);
                this.acceleration = RadiansPerSecondPerSecond.of(acceleration);
            }
        }

        public static final int TURRET_MOTOR_ID = 3; 
        public static final Current TURRET_CURRENT_LIMIT = Amps.of(30);
        public static final InvertedValue TURRET_MOTOR_INVERTED = InvertedValue.CounterClockwise_Positive;

        public static final DCMotor GEAR_BOX = DCMotor.getKrakenX60Foc(1);
        public static final MomentOfInertia MOMENT_OF_INERTIA = KilogramSquareMeters.of(0.1);
        public static final Distance ARM_LENGTH = Meters.of(0.5);
        private static final double TOLERANCE = 0.0001;

    
        // PID Gains
        // TO DO
        public static final double kS = 0.08;
        public static final double kV = 0.18;
        public static final double kA = 0.02;
        public static final double kP = 5.0;
        public static final double kI = 0.0;
        public static final double kD = 0.12;

        // Vision Constants
        //TO DO
        public static double v0 = 10.0; 
        public static double vx = 0.0;
        public static double vz = 0.0;
        public static double x1 = 5.0;
        public static double z1 = 5.0;
    }
    @Log
    private final TalonFX turretMotor;
    private final TalonFXSimState turretSimState;
    private final VoltageOut m_voltageSetter = new VoltageOut(0);

    @Log 
    private Pose3d robotPose = new Pose3d(1,1,0, new Rotation3d());
    @Log 
    private Pose3d turretPose = new Pose3d(-0.155,0.13,0.292, new Rotation3d());
    @Log 
    private Pose3d intakePose = new Pose3d(0,0.008,0, new Rotation3d());
    @Log 
    private Pose3d spindexPose = new Pose3d(0.0254,0.0235,0.12, new Rotation3d());
    @Log 
    private Pose3d climberPose = new Pose3d(0,0.00,0, new Rotation3d());

    private final StatusSignal<Angle> positionSignal;
    private final StatusSignal<AngularVelocity> velocitySignal;
    private final StatusSignal<AngularAcceleration> accelerationSignal;
    private final StatusSignal<Voltage> voltageSignal;

    private final Mechanism2d positionTracker;
    private final MechanismLigament2d ligament;

    private final SysIdRoutine sysIdRoutine;
    private final MotionMagicVoltage motionMagicVoltage = new MotionMagicVoltage(Radians.of(0));
    private TalonFXConfiguration config = new TalonFXConfiguration();

    private SingleJointedArmSim turretSim;

    @Log
    private double simPos = 0.0;

    public Turret() {
        turretMotor = new TalonFX(Constants.TURRET_MOTOR_ID, "Canivore");
        positionSignal = turretMotor.getPosition();
        velocitySignal = turretMotor.getVelocity();
        accelerationSignal = turretMotor.getAcceleration();
        voltageSignal = turretMotor.getMotorVoltage();


        positionTracker = new Mechanism2d(3, 3);
        ligament = positionTracker.getRoot("TurretCenter", 1.5, 1.5)
            .append(new MechanismLigament2d("TurretArm", Constants.ARM_LENGTH.in(Meters), 0, 6, new Color8Bit(Color.kYellow)));

        sysIdRoutine = new SysIdRoutine(
            new SysIdRoutine.Config(),
            new SysIdRoutine.Mechanism(
                (Voltage volts) -> setVoltage(volts),
                null, 
                this
            )
        );

        config.MotorOutput
            .withInverted(Constants.TURRET_MOTOR_INVERTED)
            .withNeutralMode(NeutralModeValue.Brake);
        
        config.Feedback.withSensorToMechanismRatio(Constants.GEAR_RATIO);
        config.CurrentLimits
            .withStatorCurrentLimit(Constants.TURRET_CURRENT_LIMIT.in(Amps))
            .withStatorCurrentLimitEnable(true);
        if (RobotBase.isSimulation()) {
            config.CurrentLimits
                .withSupplyCurrentLimitEnable(false)
                .withStatorCurrentLimitEnable(false);
        }

        config.Slot0.withKS(Constants.kS).withKV(Constants.kV).withKA(Constants.kA)
                    .withKP(Constants.kP).withKI(Constants.kI).withKD(Constants.kD);
        config.MotionMagic.withMotionMagicCruiseVelocity(Constants.TURRET_PROFILE_PARAMS.FAST.velocity)
                          .withMotionMagicAcceleration(Constants.TURRET_PROFILE_PARAMS.FAST.acceleration);

        turretMotor.getConfigurator().apply(config);
        turretSimState = new TalonFXSimState(turretMotor);
        BaseStatusSignal.setUpdateFrequencyForAll(100, positionSignal, velocitySignal, accelerationSignal, voltageSignal);
        
        turretSim = new SingleJointedArmSim(
        Constants.GEAR_BOX, 
        Constants.GEAR_RATIO, 
        Constants.MOMENT_OF_INERTIA.in(KilogramSquareMeters), 
        Constants.ARM_LENGTH.in(Meters), 
        Constants.TURRET_POSITIONS.MIN_POSITION.value.in(Radians),
        Constants.TURRET_POSITIONS.MAX_POSITION.value.in(Radians),
        false,
        Constants.TURRET_POSITIONS.ZERO_POSITION.value.in(Radians)
    );
    }

    /**
     * Turret formula don't worry about it
     */
    public Angle getVisionTargetAngle() {
        double v0 = Constants.v0;
        double vx = Constants.vx;
        double vz = Constants.vz;
        double x1 = Constants.x1;
        double z1 = Constants.z1;

        double d2 = Math.pow(x1, 2) + Math.pow(z1, 2);
        double d = Math.sqrt(d2);
        double cross = (vx * z1) - (vz * x1);
        
        double v_term = Math.pow(v0, 2) - (Math.pow(cross, 2) / d2);
        
        // Safety check for imaginary numbers (target moving too fast)
        if (v_term < 0) return getPosition(); 

        double v_mag = Math.sqrt(v_term);

        double y = (v_mag * (z1 / d)) + ((cross * x1) / d2);
        double x = (v_mag * (x1 / d)) - ((cross * z1) / d2);

        return Radians.of(Math.atan2(y, x));
    }

    @Override
    public void periodic() {
        ligament.setAngle(getPosition().in(Degrees));
    }

    @Override
    public Angle getPosition() {
        return positionSignal.refresh().getValue();
    }

    @Override
    public void resetPosition() {
        turretMotor.setPosition(0);
    }

    @Override
    public void setVoltage(Voltage voltage) {
        double voltsRaw = voltage.in(Volts);
        double clamped = MathUtil.clamp(voltsRaw, -12.0, 12.0);
        turretMotor.setControl(m_voltageSetter.withOutput(clamped));
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        return run(() -> {
            turretMotor.setControl(motionMagicVoltage.withPosition(motionMagicVoltage.getPositionMeasure()));
        });
    }

    @Override
    public Command moveToPositionCommand(Supplier<Constants.TURRET_POSITIONS> goalPositionSupplier) {
        return run(() -> {
            turretMotor.setControl(motionMagicVoltage.withPosition(goalPositionSupplier.get().value));
        }).until(()->{
            return Math.abs(getPosition().in(Radians)-goalPositionSupplier.get().value.in(Radians))<Constants.TOLERANCE;
        });
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Angle> goalPositionSupplier) {
        return run(() -> {
            turretMotor.setControl(motionMagicVoltage.withPosition(goalPositionSupplier.get()));
        }).until(()->{
            return Math.abs(getPosition().in(Radians)-goalPositionSupplier.get().in(Radians))<Constants.TOLERANCE;
        });
    }

    public Command trackVisionTargetCommand() {
        return moveToArbitraryPositionCommand(this::getVisionTargetAngle);
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Angle> delta) {
        Angle startPos = getPosition();
        return moveToArbitraryPositionCommand(()->delta.get().plus(startPos));
    }

    @Override
    public Command holdCurrentPositionCommand() {
        return this.runOnce(()->{
            turretMotor.setControl(motionMagicVoltage.withPosition(getPosition()));
        }).andThen(moveToCurrentGoalCommand());
    }

    @Override
    public Command resetPositionCommand() {
        return runOnce(() -> {
            resetPosition();
            turretMotor.setControl(motionMagicVoltage.withPosition(Radians.of(0)));
        });
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(() -> setVoltage(Volts.of(speed.get() * 12.0)), () -> setVoltage(Volts.of(0)));
    }

    @Override
    public Command coastMotorsCommand() {
        TalonFXConfiguration newConfig = config.clone(); // FIXME you don't need a config, just use motor.setNeutralMode()
        newConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        return this.runOnce(()->{
            turretMotor.getConfigurator().refresh(newConfig);
            turretMotor.getConfigurator().apply(newConfig);
        }).andThen(this.run(()->setVoltage(Volts.of(0))))
        .withInterruptBehavior(InterruptionBehavior.kCancelIncoming);
    }

    @Override
    public void simulationPeriodic() {
        // set the input (the voltage of the motor)
        turretSim.setInputVoltage(turretMotor.getMotorVoltage().getValueAsDouble());
        // update the sim
        turretSim.update(0.020);
        simPos = turretSim.getAngleRads();
        
        turretSimState.setRawRotorPosition(Radians.of(turretSim.getAngleRads()*Constants.GEAR_RATIO));
        turretSimState.setRotorVelocity(RadiansPerSecond.of(turretSim.getVelocityRadPerSec()*Constants.GEAR_RATIO));
    }

    @Log(groups = "components")
    public Pose3d getArmPose(){
        return new Pose3d(-0.155,
        0.13,
        0.292,
        new Rotation3d(0,0,simPos));
    }
}