package org.frc5687.robot.subsystems.elevator;

import edu.wpi.first.epilogue.Logged;
import org.frc5687.robot.util.BaseOutputs;

@Logged
public class ElevatorOutputs extends BaseOutputs {
    @Logged(name = "Desired Height (m)", importance = Logged.Importance.CRITICAL)
    public double desiredHeight = 0.0;
}
