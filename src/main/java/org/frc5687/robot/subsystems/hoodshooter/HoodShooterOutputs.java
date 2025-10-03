package org.frc5687.robot.subsystems.hoodshooter;

import org.frc5687.robot.util.BaseOutputs;

import edu.wpi.first.epilogue.Logged;

public class HoodShooterOutputs extends BaseOutputs{
    
     @Logged(name = "Shooter Target RPM", importance = Logged.Importance.DEBUG)
    public double targetRPM = 0.0;

    @Logged(name = "Hood Position (m)", importance = Logged.Importance.DEBUG)
    public double hoodTargetPosition = 0.0;
}
