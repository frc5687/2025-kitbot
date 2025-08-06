package org.frc5687.robot.commands.idle;

import org.frc5687.robot.commands.OutliersCommand;
import org.frc5687.robot.subsystems.elevator.ElevatorSubsystem;

public class IdleElevator extends OutliersCommand {

    private final ElevatorSubsystem _elevator;

    public IdleElevator(ElevatorSubsystem elevator) {
        _elevator = elevator;
        addRequirements(_elevator);
    }
    
    @Override
    protected void execute(double timestamp) {}
    
}
