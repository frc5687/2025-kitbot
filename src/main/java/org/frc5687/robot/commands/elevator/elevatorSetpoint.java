package org.frc5687.robot.commands.elevator;

import org.frc5687.robot.commands.OutliersCommand;
import org.frc5687.robot.subsystems.elevator.ElevatorSetpoint;
import org.frc5687.robot.subsystems.elevator.ElevatorSubsystem;

public class elevatorSetpoint extends OutliersCommand {

    private final ElevatorSubsystem _elevator;
    private final ElevatorSetpoint _setpoint;
    public elevatorSetpoint(ElevatorSubsystem elevator, ElevatorSetpoint setpoint) {
        _elevator = elevator;
        addRequirements(_elevator);
        _setpoint = setpoint;
        
    }
    
    @Override
    protected void execute(double timestamp) {
        _elevator.goToSetpoint(_setpoint);
    }
    
    @Override
    public boolean isFinished() {
       return _elevator.isAtDesiredHeight();
    }
}   
