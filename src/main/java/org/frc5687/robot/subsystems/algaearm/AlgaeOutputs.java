package org.frc5687.robot.subsystems.algaearm;

import edu.wpi.first.epilogue.Logged;
import org.frc5687.robot.util.BaseOutputs;

public class AlgaeOutputs extends BaseOutputs {
    @Logged(name = "Desired Angle (rad)", importance = Logged.Importance.CRITICAL)
    public AlgaeSetpoint setpoint = AlgaeSetpoint.REEF;

    @Logged(name = "Outer Wheel RPM", importance = Logged.Importance.DEBUG)
    public double outerWheelRPM = 0.0;

    @Logged(name = "Inner Wheel Voltage Command", importance = Logged.Importance.CRITICAL)
    public double innerWheelVolts = 0.0;
}
