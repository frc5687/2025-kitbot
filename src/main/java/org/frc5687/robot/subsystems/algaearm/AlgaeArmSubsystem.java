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

    public void startIntaking() {
        _outputs.innerWheelVolts = -12;
        _outputs.outerWheelRPM = -1000; // as fast as possible
    }

    public void startIdle() {
        _outputs.innerWheelVolts = -5;
        _outputs.outerWheelRPM = 0;
    }

    public void spinToRPM(double rpm) {
        _outputs.outerWheelRPM = rpm;
    }

    public void setInnerWheelVoltage(double voltage) {
        _outputs.innerWheelVolts = voltage;
    }

    public double getRPM() {
        return _inputs.outerWheelRPM;
    }
}
