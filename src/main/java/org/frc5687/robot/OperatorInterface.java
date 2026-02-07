package org.frc5687.robot;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

import org.frc5687.robot.commands.aim.AimAtProcessor;
import org.frc5687.robot.commands.elevator.elevatorSetpoint;
import org.frc5687.robot.commands.intake.GroundIntakeAlgae;
import org.frc5687.robot.commands.shoot.ShootAlgaeAtRPM;
import org.frc5687.robot.subsystems.elevator.ElevatorSetpoint;
import org.frc5687.robot.util.TunableDouble;



public class OperatorInterface {
    private final CommandPS5Controller _driverController;
    private final TunableDouble angleSetpoint = new TunableDouble("hoodshooter", "angle setpoint", 0.25);
    private final TunableDouble angleSetpoint2 = new TunableDouble("hoodshooter", "angle setpoint2", 0.5);

    private final TunableDouble speed = new TunableDouble("hoodshooter", "speed", 0.0);
    private final TunableDouble speed2 = new TunableDouble("hoodshooter", "speed2", 0.0);


    public OperatorInterface() {
        _driverController = new CommandPS5Controller(0);
    }

    public void configureCommandMapping(RobotContainer container) {
        // _driverController.L2().onTrue(new InstantCommand(()->container.getHoodShooter().goToSetpoint(angleSetpoint2.get())));

        // _driverController.L1().onTrue(new InstantCommand(()->container.getHoodShooter().goToSetpoint(0)));
        // _driverController.R1().onTrue(new InstantCommand(()->container.getHoodShooter().goToSetpoint(1)));
        // _driverController.R2().onTrue(new InstantCommand(()->container.getHoodShooter().goToSetpoint(angleSetpoint.get())));

        _driverController.L1().onTrue(new InstantCommand(()->container.getHoodShooter().setServoPosition(angleSetpoint.get())));
        // _driverController.x().whileTrue(new InstantCommand(()-> container.getHoodShooter().setDrumDutyCycle(-1.0)));
        // _driverController.y().whileTrue(new InstantCommand(()-> container.getHoodShooter().setDrumDutyCycle(-0.75)));
        // _driverController.b().whileTrue(new InstantCommand(()-> container.getHoodShooter().setDrumDutyCycle(-0.5)));
        // _driverController.a().whileTrue(new InstantCommand(()-> container.getHoodShooter().setDrumDutyCycle(0.0)));
         _driverController.cross().whileTrue(new InstantCommand(()-> container.getHoodShooter().goToSpeed(speed.get())));
         _driverController.circle().whileTrue(new InstantCommand(()-> container.getHoodShooter().goToSpeed(speed2.get())));



    }

    public CommandPS5Controller getDriverController() {
        return _driverController;
    }
}
