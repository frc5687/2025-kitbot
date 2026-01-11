package org.frc5687.robot.subsystems.elevator;

import org.frc5687.robot.Constants;

public enum ElevatorSetpoint {
    DOWN(0.0),
    PROCESSOR(0.05),
    L1(0.21),
    MID(0.45),
    L2(0.64),
    BARGE(Constants.Elevator.MAX_HEIGHT);

    public final double height;

    ElevatorSetpoint(double height) {
        this.height = height;
    }

}
