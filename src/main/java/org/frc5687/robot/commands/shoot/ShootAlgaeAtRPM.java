package org.frc5687.robot.commands.shoot;

import org.frc5687.robot.commands.OutliersCommand;
import org.frc5687.robot.subsystems.algaearm.AlgaeArmSubsystem;

import edu.wpi.first.wpilibj.Timer;

import java.util.Optional;

public class ShootAlgaeAtRPM extends OutliersCommand {

    private AlgaeArmSubsystem _algae;
    private double _rpm;
    private Optional<Double> _spinUpTime;

    public ShootAlgaeAtRPM(AlgaeArmSubsystem algae, double rpm) {
        _algae = algae;
        _rpm = rpm;
        addRequirements(algae);
    }
    @Override
    public void initialize() {
        _algae.spinToRPM(_rpm);
        _spinUpTime = Optional.empty();
    }

    @Override
    protected void execute(double timestamp) {
        if (_spinUpTime.isEmpty() && Math.abs(_rpm - _algae.getRPM()) < 50) {
            _spinUpTime = Optional.of(Timer.getFPGATimestamp());
            _algae.setInnerWheelVoltage(12);
        }
    }

    @Override
    public boolean isFinished() {
        if (_spinUpTime.isEmpty()) {
            return false;
        } else {
            return Timer.getFPGATimestamp() - _spinUpTime.get() > 1;
        }
    }
    
}
