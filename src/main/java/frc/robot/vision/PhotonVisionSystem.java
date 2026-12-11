package frc.robot.vision;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;

import java.io.IOException;
import java.util.ArrayList;
import java.util.Collections;
import java.util.function.Consumer;
import java.util.function.Supplier;

import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.photonvision.targeting.PhotonTrackedTarget;

import com.ctre.phoenix6.HootAutoReplay;
import com.ctre.phoenix6.Utils;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.networktables.IntegerArrayPublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import frc.robot.Robot;

public class PhotonVisionSystem {
    final AprilTagFieldLayout TagLayout;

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
    Supplier<Pose2d> currentRobotPose;

    PhotonPoseEstimator estimator;
    Consumer<LoggableRobotPose> poseConsumer;

    PhotonCameraSim cameraSim = new PhotonCameraSim(targetCamera);
    VisionSystemSim visionSim = new VisionSystemSim("Camera Sim");
    LoggableRobotPose[] allPoses = new LoggableRobotPose[0];

    /* Hoot replay/autologging */
    private final HootAutoReplay autoReplay = new HootAutoReplay()
        /* We need to fetch the latest result from the photoncamera when not replaying, otherwise we need to fill the list of results when we are replaying */
        .withStructArray("Camera/PoseEstimations", LoggableRobotPose.struct, () -> allPoses, val -> allPoses = val.value)
        ;

    private final StructArrayPublisher<Pose3d> tagPublisher = NetworkTableInstance.getDefault()
                .getStructArrayTopic("AdvantageScope/CustomAprilTags", Pose3d.struct)
                .publish();
    private final StructPublisher<Pose2d> visionPosePublisher = NetworkTableInstance.getDefault().getStructTopic("Vision/EstimatedPosition", Pose2d.struct).publish();
    private final StructPublisher<Pose3d> cameraPosePublisher = NetworkTableInstance.getDefault().getStructTopic("Vision/Cameras/Camera", Pose3d.struct).publish();

    private final IntegerArrayPublisher visibleTagIdsPublisher = NetworkTableInstance.getDefault().getIntegerArrayTopic("Vision/VisibleTagIds").publish();

    public PhotonVisionSystem(Consumer<LoggableRobotPose> poseConsumer, Supplier<Pose2d> currentRobotPose) {
        AprilTagFieldLayout field;
        try {
            field = new AprilTagFieldLayout(Filesystem.getDeployDirectory() + "/fields/Bunnybots_2026.json");

            System.out.println("Loaded field definition: " + field + " with " + field.getTags().size() + " April tags");
        } catch (IOException ioe) {
            System.err.println("[PhotonVisionSystem] Failed to load field definition; proceeding with empty field");
            ioe.printStackTrace();

            field = new AprilTagFieldLayout(Collections.emptyList(), 0, 0);
        }

        Pose3d[] tagPoses = field.getTags().stream()
            .map(tag -> tag.pose)
            .toArray(Pose3d[]::new);

        tagPublisher.set(tagPoses);

        TagLayout = field;

        estimator= new PhotonPoseEstimator(TagLayout, robotToCamera);
        this.poseConsumer = poseConsumer;
        this.currentRobotPose = currentRobotPose;


        // ----- Simulation
        if (Robot.isSimulation()) {
            // Create the vision system simulation which handles cameras and targets on the field.
            visionSim = new VisionSystemSim("main");
            // Add all the AprilTags inside the tag layout as visible targets to this simulated field.
            visionSim.addAprilTags(TagLayout);
            // Create simulated camera properties. These can be set to mimic your actual camera.
            var cameraProp = new SimCameraProperties();
            cameraProp.setCalibration(960, 720, Rotation2d.fromDegrees(90));
            cameraProp.setCalibError(0.35, 0.10);
            cameraProp.setFPS(15);
            cameraProp.setAvgLatencyMs(50);
            cameraProp.setLatencyStdDevMs(15);
            // Create a PhotonCameraSim which will update the linked PhotonCamera's values with visible
            // targets.
            cameraSim = new PhotonCameraSim(targetCamera, cameraProp);
            // Add the simulated camera to view the targets on this simulated field.
            visionSim.addCamera(cameraSim, robotToCamera);

            cameraSim.enableDrawWireframe(true);

            System.out.println("Vision system configured for simulation");
        }
    }

    public void periodic() {
        if (!Utils.isReplay()) {
            /* If this is not replay, get the hardware/simulated results from the camera */
            var allResults = targetCamera.getAllUnreadResults();
            var estimates = new ArrayList<LoggableRobotPose>();

            /* Process them */
            for (var result : allResults) {
                var allTargets = result.getTargets();
/*
                System.out.println("PhotoVision: Received " + allTargets.size() + " targets");
                for(var target : allTargets) {
                    System.out.println(" ID=" + target.getFiducialId()
                    + ", ambiguity=" + target.getPoseAmbiguity()
                    + ", fieldPoseExists=" + TagLayout.getTagPose(target.getFiducialId()).isPresent());
                }
                System.out.println(" Has multi-tag result: " + result.getMultiTagResult().isPresent());
*/
                long[] tagIds = allTargets.stream()
                    .mapToLong(PhotonTrackedTarget::getFiducialId)
                    .toArray();

                visibleTagIdsPublisher.set(tagIds);

                var estimate = estimator.estimateCoprocMultiTagPose(result);
                if (estimate.isEmpty()) {
                    //System.out.println("Multi-tag estimation failed; trying single-tag estimation");

                    estimate = estimator.estimateLowestAmbiguityPose(result);
                }
                estimate.ifPresent(val -> estimates.add(new LoggableRobotPose(val.estimatedPose, val.timestampSeconds)));
            }

            /* And save them so we can feed them to the drivetrain */
            allPoses = estimates.toArray(new LoggableRobotPose[0]);
        }

        /* Auto-log the poses as they come in, or pull them from the log if we're in replay */
        autoReplay.update();

        /* And process every pose we got */
        for(LoggableRobotPose pose : allPoses) {
            poseConsumer.accept(pose);
System.out.println("PhotonVisionSystem.periodic: Sending estimated pose" + pose.estimatedPose);
            visionPosePublisher.set(pose.estimatedPose.toPose2d());
        }
        cameraPosePublisher.set(new Pose3d(currentRobotPose.get()).plus(robotToCamera));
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