package org.frc5687.robot.subsystems.algaearm;

import org.frc5687.robot.RobotContainer;
import org.frc5687.robot.subsystems.OutliersSubsystem;
import org.frc5687.robot.subsystems.SubsystemIO;

public class AlgaeArmSubsystem extends OutliersSubsystem<AlgaeInputs, AlgaeOutputs> {


    public AlgaeArmSubsystem(RobotContainer container, SubsystemIO<AlgaeInputs, AlgaeOutputs> io) {
        super(container, io, new AlgaeInputs(), new AlgaeOutputs());
    }

    @Override
    protected void processInputs() {}

    @Override
    protected void periodic(AlgaeInputs inputs, AlgaeOutputs outputs) {}

    public boolean algaeDetected() {
        return _inputs.algaeDetected;
    }

    public void goToSetpoint(AlgaeSetpoint setpoint) {
        _outputs.setpoint = setpoint;
    }

    public void startIdleNoAlgae() {
        _outputs.wheelVolts = 0;
        
    }


    public void startIdle(){
        _outputs.wheelVolts = -1;
    }
    public void setInnerWheelVoltage(double voltage) {
        _outputs.wheelVolts = voltage;
    }

   
}
