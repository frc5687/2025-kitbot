package org.frc5687.robot.subsystems.hoodshooter;

import org.frc5687.robot.subsystems.SubsystemIO;

public interface HoodShooterIO extends SubsystemIO<HoodShooterInputs, HoodShooterOutputs> {
    void setPID(double kP, double kI, double kD, double kV, double kS, double kA, double kG);
}
