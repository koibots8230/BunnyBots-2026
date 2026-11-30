package frc.robot.conmmands;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.wpilibj.Filesystem;

import java.io.IOException;

public final class Vision {

  private final AprilTagFieldLayout field;

  public Vision() throws IOException {
    field = new AprilTagFieldLayout(Filesystem.getDeployDirectory() + "/fields/BunnyBots_2026.json");

    System.out.println("field=" + field);

    System.out.println("tag 1 = " + field.getTagPose(1));
  }
}
