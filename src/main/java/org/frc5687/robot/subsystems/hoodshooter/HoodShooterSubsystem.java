package org.frc5687.robot.subsystems.hoodshooter;

import org.frc5687.robot.RobotContainer;
import org.frc5687.robot.subsystems.OutliersSubsystem;

import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.math.MathUtil;

public class HoodShooterSubsystem extends OutliersSubsystem<HoodShooterInputs, HoodShooterOutputs> {
    
    public HoodShooterSubsystem(RobotContainer container, HoodShooterIO io) {
        super(container, io, new HoodShooterInputs(), new HoodShooterOutputs());
    }

    @Override
    protected void processInputs() {}

    @Override
    protected void periodic(HoodShooterInputs inputs, HoodShooterOutputs outputs) {}



    public void goToSetpoint(double setpoint){
        _outputs.hoodTargetPosition = MathUtil.clamp(setpoint, 0.0, 1.0);
    }


    public void goToSpeed(double speed){
        _outputs.speed = speed;
    }
    
    public void setDrumDutyCycle(double dutycycle){
        _outputs.dutycycle = MathUtil.clamp(dutycycle, -1.0, 1.0);
    }
    public void setServoPosition(double angle){
        _outputs.hoodTargetPosition = angle;
    }
}
