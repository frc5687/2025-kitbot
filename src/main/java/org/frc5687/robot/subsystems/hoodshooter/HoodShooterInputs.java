package org.frc5687.robot.subsystems.hoodshooter;

import org.frc5687.robot.util.BaseInputs;

import edu.wpi.first.epilogue.Logged;

public class HoodShooterInputs extends BaseInputs {
    @Logged(name = "Shooter Speed RPM", importance = Logged.Importance.DEBUG)
    public double shooterRPM = 0.0;

    @Logged(name = "Hood angle(m)", importance = Logged.Importance.DEBUG)
    public double hoodAngle = 0.0;
}
