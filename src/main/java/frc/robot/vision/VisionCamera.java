package frc.robot.vision;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.function.Supplier;
import java.util.ArrayDeque;
import java.util.Deque;

import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.photonvision.targeting.PhotonTrackedTarget;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.BooleanEntry;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.IntegerArrayPublisher;
import edu.wpi.first.networktables.IntegerPublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.Timer;

/**
 * A VisionCamera intended to encapsulate everything to support an individual
 * camera including pose-estimation and logging.
 * 
 * Information about the camera and its status will be published to
 * NetworkTables using the table <code>Vision/Cameras/[cameraName]</code>.
 */
public class VisionCamera {
    private final PhotonCamera camera;
    private final PhotonPoseEstimator poseEstimator;
    private final Transform3d robotToCamera;
    private final Supplier<Pose2d> currentRobotPose;

    private final BooleanPublisher connectedPublisher;
    private final StructPublisher<Pose2d> visionPosePublisher;
    private final StructPublisher<Pose3d> cameraPosePublisher;
    private final IntegerArrayPublisher visibleTagIdsPublisher;
    private final IntegerPublisher frameCounterPublisher;
    private long frameCounter = 0;
    private final IntegerPublisher estimateCounterPublisher;
    private long estimateCount = 0;

    private PhotonCameraSim cameraSim;

    private final BooleanEntry frameRateEnabledEntry;
    private final DoublePublisher frameRatePublisher;

    // Rolling frame timestamp window
    private final Deque<Double> frameTimestamps = new ArrayDeque<>();
    private static final double FRAME_RATE_WINDOW_SECONDS = 1.0;
    private double currentFrameRate = 0.0; // FPS
    private double lastFrameTimestamp = 0.0;
    private static final double FRAME_RATE_TIMEOUT_SECONDS = 0.5;
    private double lastVisibleTagTimestamp = 0.0;
    private static final double APRIL_TAG_VISIBLE_TIMEOUT_SECONDS = 0.25;

    public VisionCamera(String cameraName, Transform3d robotToCamera, AprilTagFieldLayout fieldLayout, Supplier<Pose2d> currentRobotPose) {
        this.camera = new PhotonCamera(cameraName);
        this.robotToCamera = robotToCamera;
        this.poseEstimator = new PhotonPoseEstimator(fieldLayout, robotToCamera);
        this.currentRobotPose = currentRobotPose;

        NetworkTable cameraTable = NetworkTableInstance.getDefault().getTable("Vision/Cameras/" + cameraName);
        connectedPublisher = cameraTable.getBooleanTopic("Connected").publish();
        cameraPosePublisher = cameraTable.getStructTopic("CameraPose", Pose3d.struct).publish();
        visionPosePublisher = cameraTable.getStructTopic("EstimatedPose", Pose2d.struct).publish();
        visibleTagIdsPublisher = cameraTable.getIntegerArrayTopic("VisibleTagIds").publish();
        frameCounterPublisher = cameraTable.getIntegerTopic("FramesReceived").publish();
        estimateCounterPublisher = cameraTable.getIntegerTopic("PoseEstimates").publish();
        frameRatePublisher = cameraTable.getDoubleTopic("FrameRate").publish();
        frameRateEnabledEntry = cameraTable.getBooleanTopic("FrameRateEnabled").getEntry(false);
        frameRateEnabledEntry.setDefault(false);
    }

    public boolean isConnected() {
        return camera.isConnected();
    }

    public List<LoggableRobotPose> getUnreadPoseEstimates() {
        var allResults = camera.getAllUnreadResults();
        var estimates = new ArrayList<LoggableRobotPose>();
        var visibleTagIds = new HashSet<Integer>();

        /* Process them */
        for (var result : allResults) {
            ++frameCounter;

            if (frameRateEnabledEntry.get()) {
                updateFrameRate(result.getTimestampSeconds());
            }

            var allTargets = result.getTargets();
/*
            System.out.println("PhotoVision: camera " + camera.getName() + " received " + allTargets.size() + " targets");
            for(var target : allTargets) {
                System.out.println(" ID=" + target.getFiducialId()
                + ", ambiguity=" + target.getPoseAmbiguity()
                + ", fieldPoseExists=" + TagLayout.getTagPose(target.getFiducialId()).isPresent());
            }
            System.out.println(" Has multi-tag result: " + result.getMultiTagResult().isPresent());
*/
            allTargets.stream().map(PhotonTrackedTarget::getFiducialId).forEach(id -> visibleTagIds.add(id));

            var estimate = poseEstimator.estimateCoprocMultiTagPose(result);
            if (estimate.isEmpty()) {
                //System.out.println("Multi-tag estimation failed; trying single-tag estimation");

                estimate = poseEstimator.estimateLowestAmbiguityPose(result);
            }
            if(estimate.isPresent()) {
                ++estimateCount;
                var val = estimate.get();
                estimates.add(new LoggableRobotPose(val.estimatedPose, val.timestampSeconds));
            }
        }

        /* And process every pose we got */
        for(LoggableRobotPose pose : estimates) {
            visionPosePublisher.set(pose.estimatedPose.toPose2d());
        }

        frameCounterPublisher.set(frameCounter);
        estimateCounterPublisher.set(estimateCount);

        double now = Timer.getFPGATimestamp();

        if(!visibleTagIds.isEmpty()) {
            visibleTagIdsPublisher.set(visibleTagIds.stream().mapToLong(Integer::longValue).toArray());
            lastVisibleTagTimestamp = now;
        } else if ((now - lastVisibleTagTimestamp) > APRIL_TAG_VISIBLE_TIMEOUT_SECONDS) {
            visibleTagIdsPublisher.set(new long[0]);
        }

        return estimates;
    }

    public void updateTelemetry() {
        connectedPublisher.set(camera.isConnected());
        cameraPosePublisher.set(new Pose3d(currentRobotPose.get()).plus(robotToCamera));
        checkFrameRateTimeout();
    }

    private void checkFrameRateTimeout() {
        if (!frameRateEnabledEntry.get()) {
            return;
        }

        double now = Timer.getFPGATimestamp();

        if (currentFrameRate != 0 && now - lastFrameTimestamp > FRAME_RATE_TIMEOUT_SECONDS) {
            frameTimestamps.clear();
            currentFrameRate = 0.0;
            frameRatePublisher.set(0.0);
        }
    }

    private void updateFrameRate(double timestampSeconds) {
        // Don't calculate FPS when diagnostics are disabled.
        if (!frameRateEnabledEntry.get()) {
            if (!frameTimestamps.isEmpty()) {
                frameTimestamps.clear();
                currentFrameRate = 0.0;
                frameRatePublisher.set(0.0);
            }
            return;
        }

        lastFrameTimestamp = Timer.getFPGATimestamp();

        frameTimestamps.addLast(timestampSeconds);

        // Remove timestamps outside the rolling window
        while (!frameTimestamps.isEmpty() &&
            timestampSeconds - frameTimestamps.peekFirst()
                > FRAME_RATE_WINDOW_SECONDS) {
            frameTimestamps.removeFirst();
        }

        // Calculate FPS using the oldest and newest samples
        if (frameTimestamps.size() >= 2) {
            double elapsedTime =
                frameTimestamps.peekLast() - frameTimestamps.peekFirst();

            currentFrameRate =
                (frameTimestamps.size() - 1) / elapsedTime;
        } else {
            currentFrameRate = 0.0;
        }

        frameRatePublisher.set(currentFrameRate);
    }

    public void addToSimulation(VisionSystemSim visionSim, SimCameraProperties cameraProperties)
    {
        cameraSim = new PhotonCameraSim(camera, cameraProperties);
        visionSim.addCamera(cameraSim, robotToCamera);
        cameraSim.enableDrawWireframe(true);
    }
}