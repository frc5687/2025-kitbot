package org.frc5687.robot.subsystems.hoodshooter;

import static edu.wpi.first.units.Units.Volts;

import org.frc5687.robot.Constants;
import org.frc5687.robot.RobotMap;
import org.frc5687.robot.RobotMap.PWM.SERVO;
import org.frc5687.robot.util.CTREUtil;
import org.frc5687.robot.util.TunableDouble;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Servo;

public class HardwareHoodShooterIO implements HoodShooterIO{

    private final TalonFX _shooter1;
    private final TalonFX _shooter2;
    private final double _targetRPM;
    private final VelocityTorqueCurrentFOC _velocityControl;
    private final DutyCycleOut _dutyCycle;
    private final Follower _shooterFollower;

    private final Servo _servo;
    private final StatusSignal<AngularVelocity> _shooterVelocity;


    private TunableDouble _kP = new TunableDouble("HoodShooter", "kP", 12.5);
    private TunableDouble _kI = new TunableDouble("HoodShooter", "kI", 0);
    private TunableDouble _kD = new TunableDouble("HoodShooter", "kD", 0.02);


    private TunableDouble _motionMagicVelocity = new TunableDouble("HoodShooter", "Motion Magic Velocity (rot.sec)", 70);
    private TunableDouble _motionMagicAcceleration = new TunableDouble("HoodShooter", "Motion Magic Accel (rot.sec^2)", 700);
    private TunableDouble _motionMagicJerk = new TunableDouble("HoodShooter", "Motion Magic Jerk (rot.sec^3)", 7000);

    public HardwareHoodShooterIO(){
        _servo = new Servo(RobotMap.PWM.SERVO.HOOD);
        _shooter1 = new TalonFX(25, "hoodshooter");
        _shooter2 = new TalonFX(26, "hoodshooter");

        _targetRPM = 0.0;

        _shooterVelocity = _shooter1.getVelocity();
        _dutyCycle = new DutyCycleOut(0.0);
        _velocityControl = new VelocityTorqueCurrentFOC(0.0);
        _shooterFollower = new Follower(20, false);

        configureMotor(_shooter1, true);
        configureMotor(_shooter2, false);

    }

    
    @Override
    public void updateInputs(HoodShooterInputs inputs) {
        StatusSignal.refreshAll(_shooterVelocity);
        inputs.shooterRPM = (_shooterVelocity.getValueAsDouble()* Constants.HoodShooter.DRUM_GEAR_RATIO)*60;
    }

    public void writeOutputs(HoodShooterOutputs outputs) {
        
        _servo.setPosition(outputs.hoodTargetPosition);
        
        _shooter1.setControl(_velocityControl.withVelocity(outputs.speed / Constants.HoodShooter.DRUM_GEAR_RATIO / 60));
        _shooter2.setControl(_velocityControl.withVelocity(outputs.speed / Constants.HoodShooter.DRUM_GEAR_RATIO / 60));

        if(_kP.hasChanged() || _kI.hasChanged() || _kD.hasChanged()){
            Slot0Configs config = new Slot0Configs().withKP(_kP.get()).withKI(_kI.get()).withKD(_kD.get());

            _shooter1.getConfigurator().apply(config);
            _shooter2.getConfigurator().apply(config);
        }

        if(_motionMagicAcceleration.hasChanged() || _motionMagicVelocity.hasChanged() || _motionMagicJerk.hasChanged()){
            MotionMagicConfigs configs = new MotionMagicConfigs()
            .withMotionMagicCruiseVelocity(_motionMagicVelocity.get())
            .withMotionMagicAcceleration(_motionMagicAcceleration.get())
            .withMotionMagicJerk(_motionMagicJerk.get());

            _shooter1.getConfigurator().apply(configs);
            _shooter2.getConfigurator().apply(configs);
        }
        
        // _shooter1.setControl(_dutyCycle.withOutput(outputs.dutycycle));
        // _shooter2.setControl(_dutyCycle.withOutput(outputs.dutycycle));
    }


    private void configureMotor(TalonFX motor, boolean isInverted) {
        var config = new TalonFXConfiguration();

        config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        config.MotorOutput.Inverted = isInverted ? InvertedValue.Clockwise_Positive
                : InvertedValue.CounterClockwise_Positive;

        config.Voltage.withPeakForwardVoltage(Volts.of(12)).withPeakReverseVoltage(Volts.of(-12));

        config.MotionMagic.MotionMagicCruiseVelocity = _motionMagicVelocity.get();
        config.MotionMagic.MotionMagicAcceleration = _motionMagicAcceleration.get();
        config.MotionMagic.MotionMagicJerk = _motionMagicJerk.get();

        config.Slot0.kP = _kP.get();
        config.Slot0.kI = _kI.get();
        config.Slot0.kD = _kD.get();

        CTREUtil.applyConfiguration(motor, config);
    }
    
}
