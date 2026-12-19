package frc.robot.vision;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;

import java.util.ArrayList;
import java.util.function.Consumer;
import java.util.function.Supplier;

import org.photonvision.PhotonCamera;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;

import com.ctre.phoenix6.HootAutoReplay;
import com.ctre.phoenix6.Utils;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import frc.robot.Robot;

public class PhotonVisionSystem {
    final AprilTagFieldLayout TagLayout;
    final ArrayList<VisionCamera> cameras = new ArrayList<VisionCamera>();

    PhotonCamera targetCamera = new PhotonCamera("RightCamera");

    /**
     * Model the camera on the right-hand side of the robot looking out from
     * underneath the intake.
     *
     * This is the "right hand camera" just like your "right arm" is on your
     * right, but people facing you look left to see that arm.
     */
    Transform3d robotToCamera = new Transform3d(
        /* X, Y, Z */
        new Translation3d(Inches.of(10.610),  // Forward (+) of center
                          Inches.of(-5.747), // Right (-) of center
                          Inches.of(8.224)), // Up (+) from floor

        /* Roll, Pitch, Yaw */
        new Rotation3d(Degrees.of(0), // No roll on a camera
                       // Pitch is 20º upwards, which means -20º in the right-handed around-Y coordinate system
                       Degrees.of(-20),
                       // Camera is slightly cross-eyed, which means right-hand camera is facing +10º around-Z coordinate system
                       // ... plus it's adjusted relative to already looking LEFT with respect to ROBOT-FORWARD
                       Degrees.of(90 + 10 ))
                       );
    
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

    public PhotonVisionSystem(AprilTagFieldLayout fieldLayout, Consumer<LoggableRobotPose> poseConsumer, Supplier<Pose2d> currentRobotPose) {
        this.TagLayout = fieldLayout;

        Pose3d[] tagPoses = fieldLayout.getTags().stream()
            .map(tag -> tag.pose)
            .toArray(Pose3d[]::new);

        tagPublisher.set(tagPoses);

        this.poseConsumer = poseConsumer;
        initCameras(currentRobotPose);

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

    private void initCameras(Supplier<Pose2d> currentRobotPose) {
        /**
         * Right camera.
         * 
         * Model the camera on the right-hand side of the robot looking out from
         * underneath the intake.
         *
         * This is the "right hand camera" just like your "right arm" is on your
         * right, but people facing you look left to see that arm.

         */
        cameras.add(new VisionCamera("RightCamera",
                    new Transform3d(
                        new Translation3d(Inches.of(10.610),  // Forward (+) of center
                                        Inches.of(-5.747), // Right (-) of center
                                        Inches.of(8.224)), // Up (+) from floor

                        /* Roll, Pitch, Yaw */
                        new Rotation3d(Degrees.of(0), // No roll on a camera
                                    // Pitch is 20º upwards, which means -20º in the right-handed around-Y coordinate system
                                    Degrees.of(-20),
                                    // Camera is slightly cross-eyed, which means right-hand camera is facing +10º around-Z coordinate system
                                    // ... plus it's adjusted relative to already looking LEFT with respect to ROBOT-FORWARD
                                    Degrees.of(90 + 10 ))
                                    ),
                    TagLayout,
                    currentRobotPose));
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