// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.io.IOException;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.Constants.ShooterConstants;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.*;
import frc.robot.commands.*;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import org.photonvision.PhotonCamera;

public class RobotContainer {
  private double MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
  private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

  /* Setting up bindings for necessary control of the swerve drive platform */
  private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
  private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
  private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();

  private final Telemetry logger = new Telemetry(MaxSpeed);

  private final CommandXboxController controller;
  private final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
  private final Shooter shooter;

  private final PhotonCamera camera1;
  private final PhotonCamera camera2;
  private final Vision vision;

  public RobotContainer() {
    shooter = new Shooter();
    controller = new CommandXboxController(0);

    camera1 = new PhotonCamera("photonvision1");
    camera2 = new PhotonCamera("photonvision2");
    vision = new Vision(camera1, camera2);
    configureBindings();
  }

  private void configureBindings() {
      // Note that X is defined as forward according to WPILib convention,
      // and Y is defined as to the left according to WPILib convention.
      drivetrain.setDefaultCommand(
          // Drivetrain will execute this command periodically
          drivetrain.applyRequest(() ->
              drive.withVelocityX(-controller.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                  .withVelocityY(-controller.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                  .withRotationalRate(-controller.getRightX() * MaxAngularRate) // Drive counterclockwise with negative X (left)
          )
      );

      // Idle while the robot is disabled. This ensures the configured
      // neutral mode is applied to the drive motors while disabled.
      final var idle = new SwerveRequest.Idle();
      RobotModeTriggers.disabled().whileTrue(
          drivetrain.applyRequest(() -> idle).ignoringDisable(true)
      );

      controller.a().whileTrue(drivetrain.applyRequest(() -> brake));
      controller.b().and(() -> Math.hypot(
                                controller.getLeftX(),
                                controller.getLeftY()
                            ) > 0.1)
                    .whileTrue(drivetrain.applyRequest(() ->
                        point.withModuleDirection(
                            new Rotation2d(
                                -controller.getLeftY(),
                                -controller.getLeftX()
                            )
                        )
                    ));
      // Run SysId routines when holding back/start and X/Y.
      // Note that each routine should be run exactly once in a single log.
      controller.back().and(controller.y()).whileTrue(drivetrain.sysIdDynamic(Direction.kForward));
      controller.back().and(controller.x()).whileTrue(drivetrain.sysIdDynamic(Direction.kReverse));
      controller.start().and(controller.y()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kForward));
      controller.start().and(controller.x()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kReverse));

      // Reset the field-centric heading on left bumper press.
      controller.leftBumper().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));

      drivetrain.registerTelemetry(logger::telemeterize);


    Trigger shootTrigger = new Trigger(() -> controller.getRightTriggerAxis() > 0.15);
    // Trigger shootTrigger = new Trigger(() -> controller.getAButton());
    shootTrigger.onTrue(shooter.setVelocityCommand(RPM.of(ShooterConstants.FLYWHEEL_RPM)));
    shootTrigger.onFalse(shooter.setVelocityCommand(RPM.of(0)));

    controller.rightBumper().whileTrue(
      VisionCommands.alignToDepot(
        vision,
        drivetrain,
        () -> controller.getLeftY() * MaxSpeed,
        () -> controller.getLeftX() * MaxSpeed
      )
    );

  }  

  public Command getAutonomousCommand() {
    return Commands.print("No autonomous command configured");
  }

}

