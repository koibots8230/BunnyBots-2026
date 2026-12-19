// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.Shooter;
import frc.robot.commands.ShooterCommands;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;


import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;

import frc.robot.vision.LoggableRobotPose;
import frc.robot.vision.PhotonVisionSystem;
import frc.robot.vision.VisionCamera;

import static edu.wpi.first.units.Units.*;

import java.io.IOException;
import java.util.ArrayList;
import java.util.Collection;
import java.util.Collections;
import java.util.function.Supplier;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

@Logged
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
  public final PhotonVisionSystem vision;
  private final Shooter shooter;

  public RobotContainer() {
    AprilTagFieldLayout field;
    try {
        field = new AprilTagFieldLayout(Filesystem.getDeployDirectory() + "/fields/Bunnybots_2026.json");
    } catch (IOException ioe) {
        System.err.println("Failed to load field definition; proceeding with empty field");
        ioe.printStackTrace();

        field = new AprilTagFieldLayout(Collections.emptyList(), 0, 0);
    }

    ArrayList<VisionCamera> cameras = new ArrayList<>();
    initCameras(field, () -> drivetrain.getState().Pose, cameras);

    vision = new PhotonVisionSystem(field, cameras, this::consumePhotonVisionMeasurement);

    shooter = new Shooter();
    controller = new CommandXboxController(0); // there is also a class called XboxController, but we dont know the difference
    configureBindings();
  }

  private void initCameras(AprilTagFieldLayout tagLayout,
                           Supplier<Pose2d> currentRobotPose,
                           Collection<VisionCamera> cameras)
  {
    /**
     * Right camera.
     *
     * Model the camera on the right-hand side of the robot looking out from
     * underneath the intake.
     *
     * This is the "right hand camera" just like your "right arm" is on your
     * right, but people facing you look left to see that arm.
    */
    cameras.add(new VisionCamera("RightCamera",
                new Transform3d(
                    new Translation3d(Inches.of(10.610),  // Forward (+) of center
                                      Inches.of(5.747),   // Left (+) of center
                                      Inches.of(8.224)),  // Up (+) from floor

                    /* Roll, Pitch, Yaw */
                    new Rotation3d(Degrees.of(0), // No roll on a camera
                                   // Pitch is 20º upwards, which means -20º in the right-handed around-Y coordinate system
                                   Degrees.of(-20),
                                   // Camera is slightly cross-eyed, which means right-hand camera is facing +10º around-Z coordinate system
                                   // ... plus it's adjusted relative to already looking LEFT with respect to ROBOT-FORWARD
                                   Degrees.of(90 + 10))
                                   ),
                tagLayout,
                currentRobotPose));
  }

  private void configureBindings() {

      // Note that X is defined as forward according to WPILib convention,
      // and Y is defined as to the left according to WPILib convention.
    Trigger shootTrigger = new Trigger(() -> controller.getRightTriggerAxis() > 0.15);
    // Trigger shootTrigger = controller.a();
    shootTrigger.onTrue(ShooterCommands.startShooter(shooter));
    shootTrigger.onFalse(ShooterCommands.stopShooter(shooter));


    
    Trigger reverseShootTrigger = new Trigger(() -> controller.getLeftTriggerAxis() > 0.15);
    // Trigger reverseShootTrigger = controller.b();
    reverseShootTrigger.onTrue(ShooterCommands.reverseShooter(shooter));  
    reverseShootTrigger.onFalse(ShooterCommands.stopShooter(shooter));


  

      drivetrain.setDefaultCommand(
          // Drivetrain will execute this command periodically
          drivetrain.applyRequest(() ->
              drive.withVelocityX(drivetrain.scaleAxis(-controller.getLeftY()) * MaxSpeed) // Drive forward with negative Y (forward)
                  .withVelocityY(drivetrain.scaleAxis(-controller.getLeftX()) * MaxSpeed) // Drive left with negative X (left)
                  .withRotationalRate(drivetrain.scaleAxis(-controller.getRightX()) * MaxAngularRate) // Drive counterclockwise with negative X (left)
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


    

    //controller.a().onTrue(shooter.updateFeedForward());//Keyboard a

    //controller.y().onTrue(shooter.startShooterCommand()); //Keyboard v

    //controller.x().onTrue(shooter.reverseShooterCommand ()); //Keyboard = C

    controller.x().onTrue(shooter.stopShootCommand()); // Keyboard = B
  }  


    public Command getAutonomousCommand() {
    return Commands.print("No autonomous command configured");
  }

  public void consumePhotonVisionMeasurement(LoggableRobotPose pose) {
    /* Super simple, should modify to support variable standard deviations */
    drivetrain.addVisionMeasurement(pose.estimatedPose.toPose2d(), pose.timestampSeconds);
  }

  public void periodic() {
    vision.periodic();
  }

  public void simulationPeriodic() {
    var drivetrainPose = drivetrain.m_simOdometry.getPoseMeters();
    vision.simPeriodic(drivetrainPose);

    var debugField = vision.getSimDebugField();
    debugField.getObject("EstimatedRobot").setPose(drivetrainPose);
  }
}

