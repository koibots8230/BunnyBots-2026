package frc.robot.vision;

import java.util.ArrayList;
import java.util.Collection;
import java.util.function.Consumer;
import java.util.function.Supplier;

import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;

import com.ctre.phoenix6.HootAutoReplay;
import com.ctre.phoenix6.Utils;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import frc.robot.Robot;

public class PhotonVisionSystem {
    final AprilTagFieldLayout TagLayout;
    final ArrayList<VisionCamera> cameras = new ArrayList<VisionCamera>();

    /* Use the current robot heading to keep track of where to target when aiming for the hub */
    private final Consumer<LoggableRobotPose> poseConsumer;

    VisionSystemSim visionSim = new VisionSystemSim("Camera Sim");
    LoggableRobotPose[] allPoses = new LoggableRobotPose[0];

    /* Hoot replay/autologging */
    private final HootAutoReplay autoReplay = new HootAutoReplay()
        /* We need to fetch the latest result from the photoncamera when not replaying, otherwise we need to fill the list of results when we are replaying */
        .withStructArray("Camera/PoseEstimations", LoggableRobotPose.struct, () -> allPoses, val -> allPoses = val.value)
        ;

    private final StructArrayPublisher<Pose3d> tagPublisher = NetworkTableInstance.getDefault()
                .getStructArrayTopic("Vision/AprilTagsFieldLayout", Pose3d.struct)
                .publish();

    public PhotonVisionSystem(AprilTagFieldLayout fieldLayout,
                              Collection<VisionCamera> cameras,
                              Consumer<LoggableRobotPose> poseConsumer)
    {
        this.TagLayout = fieldLayout;

        Pose3d[] tagPoses = fieldLayout.getTags().stream()
            .map(tag -> tag.pose)
            .toArray(Pose3d[]::new);

        tagPublisher.set(tagPoses);

        this.poseConsumer = poseConsumer;
        this.cameras.addAll(cameras);

        // ----- Simulation
        if (Robot.isSimulation()) {
            // Create the vision system simulation which handles cameras and targets on the field.
            visionSim = new VisionSystemSim("main");
            // Add all the AprilTags inside the tag layout as visible targets to this simulated field.
            visionSim.addAprilTags(TagLayout);

            // Configure each camera independently.
            for (var camera : cameras) {
                var cameraProperties = new SimCameraProperties();

                cameraProperties.setCalibration(
                    960, 720, Rotation2d.fromDegrees(90)
                );
                cameraProperties.setCalibError(0.35, 0.10);
                cameraProperties.setFPS(15);
                cameraProperties.setAvgLatencyMs(50);
                cameraProperties.setLatencyStdDevMs(15);

                camera.addToSimulation(visionSim, cameraProperties);
            }

            System.out.println("Vision system configured for simulation");
        }
    }

    public void periodic() {
        if (!Utils.isReplay()) {
            var estimates = new ArrayList<LoggableRobotPose>();

            // Collect pose estimates from all cameras
            for (var camera : cameras) {
                estimates.addAll(camera.getUnreadPoseEstimates());
            }

            // Save them so we can feed them to the drivetrain
            allPoses = estimates.toArray(new LoggableRobotPose[0]);
        }

        // Auto-log the poses as they come in, or pull them from the log
        // if we're in replay
        autoReplay.update();

        // Update telemetry for every camera
        for (var camera : cameras) {
            camera.updateTelemetry();
        }

        // Process every pose we got
        for (LoggableRobotPose pose : allPoses) {
            poseConsumer.accept(pose);
        }
    }

    public void simPeriodic(Pose2d simPose) {
        visionSim.update(simPose);
    }

    /** A Field2d for visualizing our robot and objects on the field. */
    public Field2d getSimDebugField() {
        if (!Robot.isSimulation()) return null;
        return visionSim.getDebugField();
    }
}