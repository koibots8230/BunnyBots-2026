package frc.robot.subsystems;

import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonTrackedTarget;

public class Vision {
    private final PhotonCamera camera1;
    private final PhotonCamera camera2;

    public Vision() {
        camera1 = new PhotonCamera("LeftCamera");
        camera2 = new PhotonCamera("RightCamera");
    }

    public PhotonTrackedTarget getBestTarget() {
        PhotonTrackedTarget target1 = getTargetFromCam(camera1);
        PhotonTrackedTarget target2 = getTargetFromCam(camera2);

        if (target1 != null && target2 == null){
            return target1;
        }
        if (target2 != null && target1 == null){
            return target2;
        }

        if (target1 != null && target2 != null) {
            if (Math.abs(target1.getYaw()) < Math.abs(target2.getYaw())) {
                return target1;
            } else {
                return target2;
            }
        }

        return null;
    }

    private PhotonTrackedTarget getTargetFromCam(PhotonCamera camera) {
        var results = camera.getAllUnreadResults();
        if (results.isEmpty()) return null;
        var result = results.get(results.size() - 1);

        if (result.hasTargets()) {
            return result.getBestTarget();
        } else {
            return null;
        }
    }
}
