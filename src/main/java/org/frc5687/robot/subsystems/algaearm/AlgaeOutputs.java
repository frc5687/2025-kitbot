package org.frc5687.robot.subsystems.algaearm;

import edu.wpi.first.epilogue.Logged;
import org.frc5687.robot.util.BaseOutputs;

public class AlgaeOutputs extends BaseOutputs {
    @Logged(name = "Desired Angle (rad)", importance = Logged.Importance.CRITICAL)
    public AlgaeSetpoint setpoint = AlgaeSetpoint.REEF;

    // @Logged(name = "Outer Wheel RPM", importance = Logged.Importance.DEBUG)
    // public double outerWheelRPM = 0.0;

    @Logged(name = "Wheel Volts", importance = Logged.Importance.DEBUG)
    public double wheelVolts = 0.0;
}
