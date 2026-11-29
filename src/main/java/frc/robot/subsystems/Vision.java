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

    private PhotonTrackedTarget getTargetFromCam(PhotonCamera camera) {
        var results = camera.getAllUnreadResults();
        if (results.isEmpty()) return null;
        var result = results.get(results.size() - 1);
        return result.hasTargets() ? result.getBestTarget() : null;
    }
}
