package org.frc5687.robot.subsystems.elevator;

import org.frc5687.robot.RobotContainer;
import org.frc5687.robot.subsystems.OutliersSubsystem;

public class ElevatorSubsystem extends OutliersSubsystem<ElevatorInputs, ElevatorOutputs> {
    private final ElevatorIO _elevatorIO;

    public ElevatorSubsystem(RobotContainer container, ElevatorIO io) {
        super(container, io, new ElevatorInputs(), new ElevatorOutputs());
        _elevatorIO = io;
    }

    @Override
    protected void processInputs() {}

    @Override
    protected void periodic(ElevatorInputs inputs, ElevatorOutputs outputs) {}

    public double getElevatorHeight() {
        return _inputs.heightMeters;
    }

    public void goToSetpoint(ElevatorSetpoint setpoint) {
        _outputs.desiredHeight = setpoint.height;
    }
    
    /**
     * @return Whether the elevator is currently disabled due to a safety trip
     */
    public boolean isSafetyTripped() {
        return _inputs.safetyTripped;
    }
}
