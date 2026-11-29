package frc.robot.subsystems;

import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonTrackedTarget;

@Logged
public class Vision extends SubsystemBase {
    private final PhotonCamera camera1;
    private final PhotonCamera camera2;

    public Vision(PhotonCamera cam1, PhotonCamera cam2) {
        camera1 = cam1;
        camera2 = cam2;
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
