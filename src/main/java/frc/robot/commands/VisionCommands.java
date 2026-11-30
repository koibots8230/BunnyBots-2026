package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.VisionConstants;
import frc.robot.subsystems.Vision;
import org.photonvision.targeting.PhotonTrackedTarget;
import frc.robot.subsystems.Swerve;

public class VisionCommands {
    public static Command alignToDepot(Vision vision, Swerve swerve) {
        PIDController turnPID = new PIDController(VisionConstants.TURN_PID.kp, 0, 0);
        turnPID.setSetpoint(0);

        return Commands.run(() -> {
            PhotonTrackedTarget depotTarget = vision.getBestTarget();

            double turnToDepot = 0.0;
            boolean depotVisible = (depotTarget != null);

            if (depotVisible) {
                turnToDepot = turnPID.calculate(depotTarget.getYaw());
                turnToDepot =
                    MathUtil.clamp(
                        turnToDepot,
                        -VisionConstants.MAX_TURN_SPEED,
                        VisionConstants.MAX_TURN_SPEED);
            }

            SmartDashboard.putBoolean("Vision/Depot Visible", depotVisible);
            SmartDashboard.putNumber("Vision/Turn to Depot", turnToDepot);

            swerve.drive(0, 0, turnToDepot, false);
        }, swerve)
        .finallyDo(() -> turnPID.close());
    }
}
