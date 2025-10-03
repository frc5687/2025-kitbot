package org.frc5687.robot.subsystems.hoodshooter;

import org.frc5687.robot.RobotMap;
import org.frc5687.robot.RobotMap.PWM.SERVO;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.Servo;

public class HardwareHoodShooterIO implements HoodShooterIO{

    private final TalonFX _shooter1;
    private final TalonFX _shooter2;
    private final double _targetRPM;
    private final VelocityTorqueCurrentFOC _velocityControl;
    private final Follower _shooterFollower;

    private final Servo _servo;
    private final StatusSignal<AngularVelocity> _shooterVelocity;

    public HardwareHoodShooterIO(){
        _servo = new Servo(RobotMap.PWM.SERVO.HOOD);
        _shooter1 = new TalonFX(20, "rio");
        _shooter2 = new TalonFX(21, "rio");

        _targetRPM = 0.0;

        _shooterVelocity = _shooter1.getVelocity();
        _velocityControl = new VelocityTorqueCurrentFOC(0.0);
        _shooterFollower = new Follower(20, true);
    }

    
    @Override
    public void updateInputs(HoodShooterInputs inputs) {
        StatusSignal.refreshAll(_shooterVelocity);
        inputs.shooterRPM = Units.radiansPerSecondToRotationsPerMinute(_shooterVelocity.getValueAsDouble());

        
    }

    @Override
    public void writeOutputs(HoodShooterOutputs outputs) {
        
        _servo.setPosition(outputs.hoodTargetPosition);

        _shooter1.setControl(_velocityControl.withVelocity(Units.rotationsPerMinuteToRadiansPerSecond(_targetRPM)));
        _shooter2.setControl(_shooterFollower);
    }

    @Override
    public void setPID(double kP, double kI, double kD, double kV, double kS, double kA, double kG) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'setPID'");
    }
    
}
