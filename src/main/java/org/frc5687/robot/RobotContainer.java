package org.frc5687.robot;

import org.frc5687.robot.util.EpilogueLog;
import org.frc5687.robot.util.Helpers;
import org.photonvision.PhotonCamera;
import org.frc5687.robot.commands.drive.TeleopDriveCommand;
import org.frc5687.robot.commands.idle.IdleAlgae;
import org.frc5687.robot.subsystems.algaearm.AlgaeArmSubsystem;
import org.frc5687.robot.subsystems.algaearm.HardwareAlgaeArmIO;
import org.frc5687.robot.subsystems.drive.CTREDriveIO;
import org.frc5687.robot.subsystems.drive.DriveIO;
import org.frc5687.robot.subsystems.drive.DriveSubsystem;
import org.frc5687.robot.subsystems.drive.SimDriveIO;
import org.frc5687.robot.subsystems.elevator.ElevatorSubsystem;
import org.frc5687.robot.subsystems.elevator.HardwareElevatorIO;
import org.frc5687.robot.subsystems.hoodshooter.HardwareHoodShooterIO;
import org.frc5687.robot.subsystems.hoodshooter.HoodShooterSubsystem;

import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;

public class RobotContainer implements EpilogueLog {

    private final Robot _robot;
    private final OperatorInterface _oi;

    //private final DriveSubsystem _drive;

    // private final AlgaeArmSubsystem _algae;
    // private final ElevatorSubsystem _elevator;
    // private final PhotonCamera _frontCamera;
    private final HoodShooterSubsystem _hoodShooter;
    // private final PhotonCamera _backCamera;

    public RobotContainer(Robot robot) {
        _robot = robot;

        DriveIO driveIO =new SimDriveIO(RobotMap.CAN.PIGEON.PIGEON);
                // RobotBase.isSimulation()
                //         ? new SimDriveIO(RobotMap.CAN.PIGEON.PIGEON)
                //         : new CTREDriveIO(RobotMap.CAN.PIGEON.PIGEON, Constants.SwerveModule.CAN_BUS);

        // _drive = new DriveSubsystem(this, driveIO, Constants.DriveTrain.MODULE_LOCATIONS);
        // _frontCamera = new PhotonCamera("FrontCamera");

        // _elevator = new ElevatorSubsystem(this, new HardwareElevatorIO());
        // _algae = new AlgaeArmSubsystem(this, new HardwareAlgaeArmIO());

        _hoodShooter = new HoodShooterSubsystem(this, new HardwareHoodShooterIO());
        // _vision = new VisionSubsystem(this, new HardwareVisionIO(_drive), _drive);

        _oi = new OperatorInterface();
        _oi.configureCommandMapping(this);

        configureDefaultCommands();
    }
    private void configureDefaultCommands() {
        // _drive.setDefaultCommand(
        //         new TeleopDriveCommand(
        //                 _drive,
        //                 () -> -modifyAxis(_oi.getDriverController().getLeftY()) * Constants.DriveTrain.MAX_MPS,
        //                 () -> -modifyAxis(_oi.getDriverController().getLeftX()) * Constants.DriveTrain.MAX_MPS,
        //                 () -> modifyAxis(_oi.getDriverController().getRightX()) * Constants.DriveTrain.MAX_MPS * -1.0,
        //                 () -> true // Always field relative
        //                 ));
        // // _elevator.setDefaultCommand();
        // _algae.setDefaultCommand(new IdleAlgae(_algae));
       }

    public Command getAutonomousCommand() {
        return null;
    }

    public void periodic() {}

    public static double modifyAxis(double value) {
        value = Helpers.applyDeadband(value, 0.1);
        value = Math.copySign(value * value, value);

        return value;
    }

    // public DriveSubsystem getDrive() {
    //     return _drive;
    // }

    // public AlgaeArmSubsystem getAlgae() {
    //     return _algae;
    // }

    // public ElevatorSubsystem getElevator() {
    //     return _elevator;
    // }

    public HoodShooterSubsystem getHoodShooter(){
        return _hoodShooter;
    }

    @Override
    public String getLogBase() {
        return "RobotContainer";
    }

    
}
