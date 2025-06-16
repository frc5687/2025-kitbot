package org.frc5687.robot.subsystems.algaearm;

import org.frc5687.robot.Constants;

public enum AlgaeSetpoint {
    GROUND(Constants.AlgaeArm.MIN_ANGLE),
    REEF(0.2),
    PROCESSOR(-0.57),
    BARGE(0.7);

    public final double armAngle;

    AlgaeSetpoint(double armAngle) {
        this.armAngle = armAngle;
    }
}
