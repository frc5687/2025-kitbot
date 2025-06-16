package org.frc5687.robot.subsystems.algaearm;

import edu.wpi.first.epilogue.Logged;
import org.frc5687.robot.util.BaseInputs;

@Logged
public class AlgaeInputs extends BaseInputs {
    @Logged(name = "Arm Angle (rads)", importance = Logged.Importance.CRITICAL)
    public double angleRads = 0;

    @Logged(name = "Measured Outer Wheel RPM", importance = Logged.Importance.DEBUG)
    public double outerWheelRPM = 0;

    @Logged(importance = Logged.Importance.CRITICAL)
    public boolean algaeDetected = false;
}
