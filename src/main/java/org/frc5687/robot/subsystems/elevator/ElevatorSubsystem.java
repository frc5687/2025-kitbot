package org.frc5687.robot.subsystems.elevator;

import org.frc5687.robot.RobotContainer;
import org.frc5687.robot.subsystems.OutliersSubsystem;

import edu.wpi.first.epilogue.Logged;

public class ElevatorSubsystem extends OutliersSubsystem<ElevatorInputs, ElevatorOutputs> {
    
    public ElevatorSubsystem(RobotContainer container, ElevatorIO io) {
        super(container, io, new ElevatorInputs(), new ElevatorOutputs());
    }

    @Override
    protected void processInputs() {}

    @Override
    protected void periodic(ElevatorInputs inputs, ElevatorOutputs outputs) {}

    @Logged
    public double getElevatorHeight() {
        return _inputs.heightMeters;
    }

    public boolean isAtDesiredHeight(){
        if(Math.abs(_outputs.desiredHeight - getElevatorHeight()) < 0.02){
            return true;
        }else{
            return false;
        }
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
