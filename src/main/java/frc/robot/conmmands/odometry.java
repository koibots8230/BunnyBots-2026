package frc.robot.conmmands;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import java.util.List;

public final class odometry {
    private static AprilTag tag(
      int id, double xMeters, double yMeters, double zMeters, double yawDegrees) {
      return new AprilTag(
        id,
        new Pose3d(
          xMeters,
          yMeters,
          zMeters,
          new Rotation3d(0.0, 0.0, Math.toRadians(yawDegrees))));
    }
    public static AprilTagFieldLayout create(
      double fieldLengthMeters,
      double fieldWidthMeters) {
List<AprilTag> tags = List.of(
  tag(1, 12.537694, 0.1075944, 0.3302, 90),
  tag(2, 16.395446, 1.048258, 0.3302, 180),
  tag(3, 14.261846, 2.375662, 0.254, 180),
  tag (4, 15.950946, 8.071104, 0.336296, 270),
  tag (5, 14.057884, 8.071104, 0.336296, 270),
  tag (6, 2.483104, 8.071104, 0.336296, 270),
  tag (7, 0.590296, 8.071104, 0.336296, 270),
  tag(8, 2.279396, 2.375662, 0.254, 0),
  tag(9, 0.146304, 1.048258, 0.3302, 0),
  tag(10, 4.003294, 0.107696, 0.3302, 90)
  );
          return null;
      }
}
