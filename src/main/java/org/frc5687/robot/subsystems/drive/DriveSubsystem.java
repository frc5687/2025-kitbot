package org.frc5687.robot.subsystems.drive;

import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.swerve.SwerveSetpoint;
import com.pathplanner.lib.util.swerve.SwerveSetpointGenerator;

import edu.wpi.first.epilogue.NotLogged;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import java.util.Optional;

import org.frc5687.robot.Constants;
import org.frc5687.robot.RobotContainer;
import org.frc5687.robot.subsystems.OutliersSubsystem;

public class DriveSubsystem extends OutliersSubsystem<DriveInputs, DriveOutputs> {
    private SwerveDrivePoseEstimator _estimator;
    private final DriveIO _driveIO;
    @NotLogged private final SwerveDriveKinematics _kinematics;

    private final Translation2d[] _moduleLocations;
    private final SwerveSetpointGenerator _setpointGenerator;
    private SwerveSetpoint _currentSetpoint;

    private final RobotConfig _robotConfig;

    public DriveSubsystem(RobotContainer container, DriveIO io, Translation2d[] moduleLocations) {
        super(container, io, new DriveInputs(), new DriveOutputs());
        _driveIO = io;
        _moduleLocations = moduleLocations;

        _kinematics = new SwerveDriveKinematics(moduleLocations);        

        _robotConfig =
                new RobotConfig(
                        Units.Kilograms.of(Constants.DriveTrain.ROBOT_WEIGHT),
                        Units.KilogramSquareMeters.of(8.085),
                        new ModuleConfig(
                                Constants.SwerveModule.WHEEL_RADIUS,
                                Constants.SwerveModule.MAX_LINEAR_SPEED,
                                Constants.SwerveModule.COEFFICIENT_OF_FRICTION,
                                DCMotor.getKrakenX60Foc(1).withReduction(Constants.SwerveModule.GEAR_RATIO_DRIVE),
                                Constants.SwerveModule.DRIVE_CURRENT_LIMIT,
                                1),
                        moduleLocations[0],
                        moduleLocations[1],
                        moduleLocations[2],
                        moduleLocations[3]);

        _setpointGenerator =
                new SwerveSetpointGenerator(
                        _robotConfig,
                        DCMotor.getKrakenX60Foc(1).freeSpeedRadPerSec
                                / Constants.SwerveModule.GEAR_RATIO_STEER
                        );

        _currentSetpoint =
                new SwerveSetpoint(
                        new ChassisSpeeds(),
                        _inputs.measuredStates,
                        DriveFeedforwards.zeros(_robotConfig.numModules));

    }

    @Override
    protected void processInputs() {
        // initialize once we have the values.
        if (_estimator == null) {
            _estimator = new SwerveDrivePoseEstimator(_kinematics, _inputs.yawPosition, _inputs.modulePositions, Pose2d.kZero);
            _estimator.setVisionMeasurementStdDevs(VecBuilder.fill(0.9, 0.9, 9.0));
        } else {
            _estimator.update(_inputs.yawPosition, _inputs.modulePositions);
        }
    }

    @Override
    protected void periodic(DriveInputs inputs, DriveOutputs outputs) {
        updateSetpoint();
        outputs.desiredStates = _currentSetpoint.moduleStates();
    }

    public void setDesiredChassisSpeeds(ChassisSpeeds speeds) {
        _outputs.desiredSpeeds = speeds;
    }

    private void updateSetpoint() {
        _currentSetpoint =
                _setpointGenerator.generateSetpoint(
                        _currentSetpoint, _outputs.desiredSpeeds, Constants.UPDATE_PERIOD);
    }

    public Rotation2d getEstimatedHeading() {
        return getEstimatedPosition().getRotation();
    }

    public void zeroIMU() {
        Optional<Alliance> alliance = DriverStation.getAlliance();
        if (alliance.isPresent() && alliance.get() == Alliance.Blue) {
            _driveIO.setYaw(Rotation2d.fromDegrees(180));
        } else {
            _driveIO.setYaw(Rotation2d.fromDegrees(0));
        }
    }

    public void addVisionMeasurement(Pose2d visionRobotPoseMeters, double timestamps) {
        _estimator.addVisionMeasurement(visionRobotPoseMeters, timestamps);
    }

    public Pose2d getEstimatedPosition() {
        return _estimator.getEstimatedPosition();
    }

    public void runCharacterization(double output) {
        _driveIO.runCharacterization(output);
    }

}