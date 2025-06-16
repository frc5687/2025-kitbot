package org.frc5687.robot.commands.idle;

import org.frc5687.robot.commands.OutliersCommand;
import org.frc5687.robot.subsystems.algaearm.AlgaeArmSubsystem;

public class IdleAlgae extends OutliersCommand {

    private final AlgaeArmSubsystem _arm;

    public IdleAlgae(AlgaeArmSubsystem arm) {
        _arm = arm;
        addRequirements(_arm);
    }

    @Override
    public void initialize() {
        _arm.startIdle();
    }

    @Override
    protected void execute(double timestamp) {}
    
}
