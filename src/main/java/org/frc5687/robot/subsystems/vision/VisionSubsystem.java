package org.frc5687.robot.subsystems.vision;

import edu.wpi.first.epilogue.Logged.Importance;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;

import java.util.*;
import java.util.stream.Collectors;
import org.frc5687.robot.RobotContainer;
import org.frc5687.robot.subsystems.OutliersSubsystem;
import org.frc5687.robot.subsystems.drive.DriveSubsystem;
import org.frc5687.robot.util.FieldConstants;
import org.frc5687.robot.util.vision.AprilTagObservation;
import org.frc5687.robot.util.vision.NeuralPipelineObservation;

public class VisionSubsystem extends OutliersSubsystem<VisionInputs, VisionOutputs> {
    private static final double MAX_LATENCY_MS = 100.0;
    private static final double MAX_AMBIGUITY = 0.2;
    private static final double MAX_DISTANCE = 4.0;
    private static final double MIN_CONFIDENCE = 0.7;

    private final DriveSubsystem _drive;

    public VisionSubsystem(RobotContainer container, VisionIO io, DriveSubsystem drive) {
        super(container, io, new VisionInputs(), new VisionOutputs());
        setPipelineIndex("north", 0);
        setPipelineIndex("southeast", 0);
        _drive = drive;
    }

    public static boolean isValidTag(AprilTagObservation observation) {
        if (observation == null) return false;

        boolean isValidId = false;
        for (int id : FieldConstants.Reef.blueAllianceTagIds) {
            if (id == observation.getId()) {
                isValidId = true;
                break;
            }
        }
        if (!isValidId) return false;

        double latencyMs = observation.getLatency() * 1000.0;
        double ambiguity = observation.getAmbiguity();
        double distance = observation.get2dDistance();
        double confidence = observation.getConfidence();

        return ambiguity < MAX_AMBIGUITY
                && latencyMs < MAX_LATENCY_MS
                && distance < MAX_DISTANCE
                && confidence >= MIN_CONFIDENCE;
    }

    public List<AprilTagObservation> getValidTags() {
        List<AprilTagObservation> validTags = new ArrayList<>();
        for (List<AprilTagObservation> observations : _inputs.cameraAprilTagObservations.values()) {
            for (AprilTagObservation observation : observations) {
                if (isValidTag(observation)) {
                    validTags.add(observation);
                }
            }
        }
        return validTags;
    }

    @Override
    protected void periodic(VisionInputs inputs, VisionOutputs outputs) {
        List<Pose2d> robotPoses = new ArrayList<>();
        List<RobotPoseEstimate> estimates = new ArrayList<>();
        for (var poseEstimate : inputs.estimatedPoses.values()) {
            estimates.add(poseEstimate);
            Pose2d pose = poseEstimate.getPose3d().toPose2d();
            robotPoses.add(pose);
            _drive.addVisionMeasurement(pose, poseEstimate.timestampSeconds);
        }

        log("VisionPoses", robotPoses, Pose2d.struct, Importance.CRITICAL);

        List<Pose2d> neuralDetections = new ArrayList<>();
        for (var observations : inputs.cameraNeuralPipelineObservations.values()) {
            for (var obs : observations) {
                neuralDetections.add(
                        new Pose2d(
                                obs.getX(),
                                obs.getY(),
                                obs.getClassId() == 0
                                        ? Rotation2d.kZero
                                        : Rotation2d.kCW_90deg)); // visually see the difference between coral and algae
            }
        }
        log("Raw Neural Detections", neuralDetections, Pose2d.struct, Importance.CRITICAL);
    }

    private List<AprilTagObservation> filterValidTags(List<AprilTagObservation> observations) {
        return observations.stream().filter(VisionSubsystem::isValidTag).collect(Collectors.toList());
    }

    @Override
    protected void processInputs() {}

    public void setPipelineIndex(String cameraName, int pipelineIndex) {
        _outputs.targetPipelines.put(cameraName, pipelineIndex);
    }

    public Optional<NeuralPipelineObservation> getClosestNeuralObservationOfType(
            String cameraName, int classId) {
        Optional<NeuralPipelineObservation> res = Optional.empty();
        var dist = Double.POSITIVE_INFINITY;
        for (var obs : _inputs.cameraNeuralPipelineObservations.get(cameraName)) {
            if (obs.getClassId() == classId && obs.getDistance() < dist) {
                res = Optional.of(obs);
                dist = obs.getDistance();
            }
        }
        return res;
    }
}
