package org.frc5687.robot.subsystems.algaearm;

import org.frc5687.robot.Constants;

public enum AlgaeSetpoint {
    GROUND(-0.42),
    REEF(0.28),
    PROCESSOR(0.28),
    BARGE(Constants.AlgaeArm.MAX_ANGLE - 0.2);

    public final double armAngle;

    AlgaeSetpoint(double armAngle) {
        this.armAngle = armAngle;
    }
}
