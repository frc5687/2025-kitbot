package org.frc5687.robot;

import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

import org.frc5687.robot.commands.aim.AimAtProcessor;
import org.frc5687.robot.commands.aim.AimAtReef;
import org.frc5687.robot.commands.elevator.elevatorSetpoint;
import org.frc5687.robot.commands.intake.GroundIntakeAlgae;
import org.frc5687.robot.commands.shoot.ShootAlgaeAtRPM;
import org.frc5687.robot.subsystems.elevator.ElevatorSetpoint;

;

public class OperatorInterface {
    private final CommandPS5Controller _driverController;

    public OperatorInterface() {
        _driverController = new CommandPS5Controller(0);
    }

    public void configureCommandMapping(RobotContainer container) {
        // _driverController.L2().whileTrue(new GroundIntakeAlgae(container.getAlgae(), container.getElevator()));
        // _driverController.cross().whileTrue(new AimAtProcessor(container.getAlgae(), container.getElevator()));
        // _driverController.R2().whileTrue(new ShootAlgaeAtRPM(container.getAlgae(), 2000));
        // _driverController.triangle().whileTrue(new AimAtReef(container.getAlgae(), container.getElevator()));
        _driverController.square().onTrue(new elevatorSetpoint(container.getElevator(), ElevatorSetpoint.MID));
        _driverController.cross().onTrue(new elevatorSetpoint(container.getElevator(), ElevatorSetpoint.DOWN));
        _driverController.triangle().onTrue(new elevatorSetpoint(container.getElevator(), ElevatorSetpoint.L1));
        _driverController.circle().onTrue(new elevatorSetpoint(container.getElevator(), ElevatorSetpoint.BARGE));


        
    }

    public CommandPS5Controller getDriverController() {
        return _driverController;
    }
}
