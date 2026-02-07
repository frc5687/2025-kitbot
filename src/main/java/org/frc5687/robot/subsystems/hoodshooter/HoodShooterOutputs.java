package org.frc5687.robot.subsystems.hoodshooter;

import org.frc5687.robot.util.BaseOutputs;

import edu.wpi.first.epilogue.Logged;

public class HoodShooterOutputs extends BaseOutputs{
    
     @Logged(name = "Shooter dutycycle", importance = Logged.Importance.DEBUG)
    public double dutycycle = 0.0;

    @Logged(name = "Hood Position (m)", importance = Logged.Importance.DEBUG)
    public double hoodTargetPosition = 0.0;

    @Logged(name = "Hood target position microseconds", importance = Logged.Importance.DEBUG)
    public int microseconds = 1500;



    @Logged(name = "speed", importance = Logged.Importance.DEBUG)
    public double speed = 0.0;
}
