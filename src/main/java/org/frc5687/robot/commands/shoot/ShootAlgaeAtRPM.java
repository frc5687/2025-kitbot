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
       _algae.setInnerWheelVoltage(12);
    }

    @Override
    public void execute(double timestamp){}
    @Override
    public boolean isFinished() {
        return _algae.algaeDetected();
    }
}
