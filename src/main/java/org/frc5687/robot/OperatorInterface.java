package org.frc5687.robot;

import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

import org.frc5687.robot.commands.aim.AimAtProcessor;
import org.frc5687.robot.commands.aim.AimAtReef;
import org.frc5687.robot.commands.intake.GroundIntakeAlgae;
import org.frc5687.robot.commands.shoot.ShootAlgaeAtRPM;

;

public class OperatorInterface {
    private final CommandXboxController _driverController;

    public OperatorInterface() {
        _driverController = new CommandXboxController(0);
    }

    public void configureCommandMapping(RobotContainer container) {
        _driverController.leftTrigger().whileTrue(new GroundIntakeAlgae(container.getAlgae(), container.getElevator()));
        _driverController.a().onTrue(new AimAtProcessor(container.getAlgae(), container.getElevator()));
        _driverController.rightTrigger().onTrue(new ShootAlgaeAtRPM(container.getAlgae(), 2000));
        _driverController.y().onTrue(new AimAtReef(container.getAlgae(), container.getElevator()));
    }

    public CommandXboxController getDriverController() {
        return _driverController;
    }
}
