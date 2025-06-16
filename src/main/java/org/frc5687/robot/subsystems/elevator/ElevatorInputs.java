package org.frc5687.robot.subsystems.elevator;

import edu.wpi.first.epilogue.Logged;
import org.frc5687.robot.util.BaseInputs;

@Logged
public class ElevatorInputs extends BaseInputs {
    @Logged(name = "Elevator Height (m)", importance = Logged.Importance.DEBUG)
    public double heightMeters = 0.0;

    @Logged(name = "Average Motor Current", importance = Logged.Importance.DEBUG)
    public double averageCurrent = 0.0;

    @Logged(name = "Safety Tripped", importance = Logged.Importance.CRITICAL)
    public boolean safetyTripped = false;
}
