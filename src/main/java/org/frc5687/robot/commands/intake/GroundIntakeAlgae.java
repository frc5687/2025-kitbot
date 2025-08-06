package org.frc5687.robot.commands.intake;

import org.frc5687.robot.commands.OutliersCommand;
import org.frc5687.robot.subsystems.algaearm.AlgaeArmSubsystem;
import org.frc5687.robot.subsystems.algaearm.AlgaeSetpoint;
import org.frc5687.robot.subsystems.elevator.ElevatorSetpoint;
import org.frc5687.robot.subsystems.elevator.ElevatorSubsystem;

public class GroundIntakeAlgae extends OutliersCommand{

    private final AlgaeArmSubsystem _arm;
    private final ElevatorSubsystem _elevator;

    public GroundIntakeAlgae(AlgaeArmSubsystem arm, ElevatorSubsystem elevator) {
        _arm = arm;
        _elevator = elevator;
        addRequirements(_arm, _elevator);
    }
    @Override
    public void initialize() {
        _elevator.goToSetpoint(ElevatorSetpoint.DOWN);
        _arm.setInnerWheelVoltage(-12);
        _arm.spinToRPM(-6000);
        _arm.goToSetpoint(AlgaeSetpoint.GROUND);
    }

    @Override
    protected void execute(double timestamp) {}

    @Override
    public boolean isFinished() {
        return _arm.algaeDetected();
    }
    
}
