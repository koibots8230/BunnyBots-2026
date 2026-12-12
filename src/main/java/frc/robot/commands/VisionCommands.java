package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.VisionConstants;

import java.util.function.DoubleSupplier;
import org.photonvision.targeting.PhotonTrackedTarget;

import com.ctre.phoenix6.mechanisms.swerve.LegacySwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Vision;

public class VisionCommands {

    public static Command alignToDepot(
        Vision vision,
        CommandSwerveDrivetrain drivetrain,
        SwerveRequest.FieldCentric driveRequest,
        DoubleSupplier xInput,
        DoubleSupplier yInput,
        DoubleSupplier rotInput) {
            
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
                        turnToDepot, -VisionConstants.MAX_TURN_SPEED, VisionConstants.MAX_TURN_SPEED);
            } else {
                turnToDepot = rotInput.getAsDouble();
            }

            SmartDashboard.putBoolean("Vision/Depot Visible", depotVisible);
            SmartDashboard.putNumber("Vision/Turn to Depot", turnToDepot);

            drivetrain.setControl(
                driveRequest
                    .withVelocityX(xInput.getAsDouble())
                    .withVelocityY(yInput.getAsDouble())
                    .withRotationalRate(-turnToDepot)
            );

        }, drivetrain)
        .finallyDo(() -> turnPID.close());
    }
}
