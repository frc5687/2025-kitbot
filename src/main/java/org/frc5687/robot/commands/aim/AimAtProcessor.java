package org.frc5687.robot.commands.aim;

import org.frc5687.robot.commands.OutliersCommand;
import org.frc5687.robot.subsystems.algaearm.AlgaeArmSubsystem;
import org.frc5687.robot.subsystems.algaearm.AlgaeSetpoint;
import org.frc5687.robot.subsystems.elevator.ElevatorSetpoint;
import org.frc5687.robot.subsystems.elevator.ElevatorSubsystem;

public class AimAtProcessor extends OutliersCommand{

    private final AlgaeArmSubsystem _arm;
    private final ElevatorSubsystem _elevator;

    public AimAtProcessor(AlgaeArmSubsystem arm, ElevatorSubsystem elevator) {
        _arm = arm;
        _elevator = elevator;
        addRequirements(_arm, _elevator);
    }
    @Override
    public void initialize() {
        _elevator.goToSetpoint(ElevatorSetpoint.PROCESSOR);
        _arm.goToSetpoint(AlgaeSetpoint.PROCESSOR);
    }

    @Override
    protected void execute(double timestamp) {}

    @Override
    public boolean isFinished() {
        return false; // FIXME
    }
    
}
