package org.frc5687.robot;

import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;

import org.frc5687.robot.commands.intake.GroundIntakeAlgae;
import org.frc5687.robot.commands.shoot.ShootAlgaeAtRPM;

;

public class OperatorInterface {
    private final CommandPS5Controller _driverController;

    public OperatorInterface() {
        _driverController = new CommandPS5Controller(0);
    }

    public void configureCommandMapping(RobotContainer container) {
        _driverController.triangle().onTrue(new GroundIntakeAlgae(container.getAlgae(), container.getElevator()));
        _driverController.circle().onTrue(new ShootAlgaeAtRPM(container.getAlgae(), 3000));
    }

    public CommandPS5Controller getDriverController() {
        return _driverController;
    }
}
