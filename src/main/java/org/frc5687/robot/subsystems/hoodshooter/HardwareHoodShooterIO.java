package org.frc5687.robot.subsystems.hoodshooter;

import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.Volts;

import java.io.ObjectInputFilter.Status;

import org.frc5687.robot.Constants;
import org.frc5687.robot.RobotMap;
import org.frc5687.robot.RobotMap.CAN.CANCODER;
import org.frc5687.robot.RobotMap.PWM.SERVO;
import org.frc5687.robot.util.CTREUtil;
import org.frc5687.robot.util.TunableDouble;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.revrobotics.servohub.ServoChannel;
import com.revrobotics.servohub.ServoHub;
import com.revrobotics.servohub.ServoChannel.ChannelId;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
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

    private final ServoHub _hub;
    private final ServoChannel _servochannel;
    private final StatusSignal<AngularVelocity> _shooterVelocity;
    
    private final CANcoder _cancoder;
    private final StatusSignal<Angle> _encoderAngle;

    private TunableDouble _kP = new TunableDouble("HoodShooter", "kP", 9);
    private TunableDouble _kI = new TunableDouble("HoodShooter", "kI", 0);
    private TunableDouble _kD = new TunableDouble("HoodShooter", "kD", 0.01);

    private double _lastOutput = 0.0;
    private double _lastInput = 0.0;
    private double _positionTolerance = 0.01;
    private TunableDouble _stepSize = new TunableDouble("servo", "servoStepSize", 1);

    private TunableDouble _motionMagicVelocity = new TunableDouble("HoodShooter", "Motion Magic Velocity (rot.sec)", 70);
    private TunableDouble _motionMagicAcceleration = new TunableDouble("HoodShooter", "Motion Magic Accel (rot.sec^2)", 700);
    private TunableDouble _motionMagicJerk = new TunableDouble("HoodShooter", "Motion Magic Jerk (rot.sec^3)", 7000);

    public HardwareHoodShooterIO(){
        _hub = new ServoHub(1); 
        _servochannel = _hub.getServoChannel(ChannelId.kChannelId0);
        _servochannel.setPowered(true);
        _servochannel.setEnabled(true);

        _shooter1 = new TalonFX(25, "hoodshooter");
        _shooter2 = new TalonFX(26, "hoodshooter");
        _targetRPM = 0.0;
        _lastInput = 1.0;
        _shooterVelocity = _shooter1.getVelocity();
        _dutyCycle = new DutyCycleOut(0.0);
        _velocityControl = new VelocityTorqueCurrentFOC(0.0);
        _shooterFollower = new Follower(20, false);

        _cancoder = new CANcoder(RobotMap.CAN.CANCODER.HOOD, "hoodshooter");
        _encoderAngle = _cancoder.getAbsolutePosition();
        configureMotor(_shooter1, true);
        configureMotor(_shooter2, false);
        configureCancoder();
    }

    
    @Override
    public void updateInputs(HoodShooterInputs inputs) {
        StatusSignal.refreshAll(_shooterVelocity, _encoderAngle);
        inputs.hoodAngle = (_encoderAngle.getValueAsDouble());
        _lastInput = inputs.hoodAngle;
        inputs.shooterRPM = (_shooterVelocity.getValueAsDouble()* Constants.HoodShooter.DRUM_GEAR_RATIO)*60;
    }

    public void writeOutputs(HoodShooterOutputs outputs) {

        if((Math.abs(_lastInput - outputs.hoodTargetPosition) >= _positionTolerance)){
            if(_lastInput > outputs.hoodTargetPosition){
                outputs.microseconds -=((int)_stepSize.get());
                outputs.microseconds = MathUtil.clamp(outputs.microseconds, 500, 2500);
            }else{
                outputs.microseconds += ((int)_stepSize.get());
                outputs.microseconds = MathUtil.clamp(outputs.microseconds, 500, 2500);
            }
        }
        _servochannel.setPulseWidth(outputs.microseconds);
        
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
        
        _lastOutput = outputs.hoodTargetPosition;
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
    
     private void configureCancoder() {
        var _cancoderConfigs = new CANcoderConfiguration();
        _cancoderConfigs.MagnetSensor.withAbsoluteSensorDiscontinuityPoint(Rotations.of(1));
        _cancoderConfigs.MagnetSensor.MagnetOffset = Constants.HoodShooter.HOOD_OFFSET;
        _cancoderConfigs.MagnetSensor.SensorDirection = SensorDirectionValue.Clockwise_Positive;
        _cancoder.getConfigurator().apply(_cancoderConfigs);
        // CTREUtil.applyConfiguration(_cancoder, _cancoderConfigs);
    }
}
