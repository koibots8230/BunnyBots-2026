package frc.robot.vision;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.function.Supplier;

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
import edu.wpi.first.networktables.IntegerArrayPublisher;
import edu.wpi.first.networktables.IntegerPublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;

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
            visibleTagIdsPublisher.set(visibleTagIds.stream().mapToLong(Integer::longValue).toArray());

            return estimates;
        }

        public void updateTelemetry() {
            connectedPublisher.set(camera.isConnected());
            cameraPosePublisher.set(new Pose3d(currentRobotPose.get()).plus(robotToCamera));
        }

    public void addToSimulation(VisionSystemSim visionSim, SimCameraProperties cameraProperties)
    {
        cameraSim = new PhotonCameraSim(camera, cameraProperties);
        visionSim.addCamera(cameraSim, robotToCamera);
        cameraSim.enableDrawWireframe(true);
    }
}