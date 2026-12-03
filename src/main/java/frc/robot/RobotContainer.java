// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.io.IOException;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.Velocity;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.Constants.ShooterConstants;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Shooter;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

public class RobotContainer {
  private double MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
  private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

  /* Setting up bindings for necessary control of the swerve drive platform */
  private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
  private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
  private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();

  private final SwerveRequest.FieldCentricFacingAngle driveFacingAngle = new SwerveRequest.FieldCentricFacingAngle()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors

  private boolean isPointAndTurn = false;
  private Rotation2d targetHeading = Rotation2d.kZero;
  private double velocityX = 0;
  private double velocityY = 0;

  private final Telemetry logger = new Telemetry(MaxSpeed);

  private final CommandXboxController controller;
  private final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
  private final Shooter shooter;

  public RobotContainer() {
    shooter = new Shooter();
    controller = new CommandXboxController(0);

    driveFacingAngle.HeadingController.setPID(
      Constants.drivetrainPointConstants.POINT_PID.kp, 
      Constants.drivetrainPointConstants.POINT_PID.ki, 
      Constants.drivetrainPointConstants.POINT_PID.kd);
    driveFacingAngle.HeadingController.enableContinuousInput(-Math.PI, Math.PI);

    configureBindings();
  }

  private SwerveRequest determineSweveDriveConfig() {
    double velocityX = -controller.getLeftY() * MaxSpeed;
    double velocityY = -controller.getLeftX() * MaxSpeed;

    if (isPointAndTurn) {    
      double rightX = -controller.getRightX();
      double rightY = -controller.getRightY();

      // Only update the target angle when the stick is pushed past 50%
      if (Math.hypot(rightX, rightY) > 0.5) {
        targetHeading = new Rotation2d(rightY, rightX);
      }

      return driveFacingAngle
        .withVelocityX(velocityX)
        .withVelocityY(velocityY)
        .withTargetDirection(targetHeading);
    } else {
      return drive
        .withVelocityX(velocityX)
        .withVelocityY(velocityY)
        .withRotationalRate(-controller.getRightX() * MaxAngularRate);
    }
  }

  private void configureBindings() {
      // Note that X is defined as forward according to WPILib convention,
      // and Y is defined as to the left according to WPILib convention.
      drivetrain.setDefaultCommand(
          drivetrain.applyRequest(this::determineSweveDriveConfig)   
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
  }  

  public Command getAutonomousCommand() {
    return Commands.print("No autonomous command configured");
  }

}

