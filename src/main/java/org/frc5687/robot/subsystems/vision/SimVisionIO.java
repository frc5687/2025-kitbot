package org.frc5687.robot.subsystems.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import java.util.HashMap;
import java.util.Map;
import org.frc5687.robot.Constants;
import org.frc5687.robot.subsystems.drive.DriveSubsystem;
import org.frc5687.robot.subsystems.vision.Camera.VisionResult;
import org.frc5687.robot.util.FieldConstants;
import org.photonvision.simulation.VisionSystemSim;

public class SimVisionIO implements VisionIO {

    private final Map<String, Camera> _cams;
    private final VisionSystemSim _visionSim;
    private final DriveSubsystem _drive;

    public SimVisionIO(DriveSubsystem drive) {
        _visionSim = new VisionSystemSim("MainVision");
        AprilTagFieldLayout layout = null;
        layout = FieldConstants.aprilTagLayout;
        _visionSim.addAprilTags(layout);

        _cams = new HashMap<>();
        _cams.put(
                "north",
                new SimulatedPhotonVisionCamera(
                        "north", Constants.Vision.ROBOT_TO_NORTH_CAM, _visionSim, drive));
        _cams.put(
                "southeast",
                new SimulatedPhotonVisionCamera(
                        "southeast", Constants.Vision.ROBOT_TO_SE_CAM, _visionSim, drive));
        _drive = drive;
    }

    @Override
    public void updateInputs(VisionInputs inputs) {
        _visionSim.update(_drive.getEstimatedPosition());

        inputs.cameraAprilTagObservations.clear();
        inputs.cameraNeuralPipelineObservations.clear();
        inputs.estimatedPoses.clear();

        for (var entry : _cams.entrySet()) {
            String name = entry.getKey();
            Camera cam = entry.getValue();
            VisionResult res = cam.getLatestResult();
            inputs.cameraAprilTagObservations.put(name, res.tags());
            inputs.cameraNeuralPipelineObservations.put(name, res.neuralObservations());
            if (res.poseEstimate().isPresent()) {
                inputs.estimatedPoses.put(name, res.poseEstimate().get());
            }
        }
    }

    @Override
    public void writeOutputs(VisionOutputs outputs) {
        for (var entry : outputs.targetPipelines.entrySet()) {
            _cams.get(entry.getKey()).setPipelineIndex(entry.getValue());
        }
    }
}
