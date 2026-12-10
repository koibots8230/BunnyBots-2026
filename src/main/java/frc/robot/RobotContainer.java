// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Shooter;
import frc.robot.commands.ShooterCommands;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

@Logged
public class RobotContainer {
  private final double maxSpeed = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
  private final double maxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond);

  private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
      .withDeadband(maxSpeed * 0.1)
      .withRotationalDeadband(maxAngularRate * 0.1)
      .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
  private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
  private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();

  private final Telemetry logger = new Telemetry(maxSpeed);
  private final CommandXboxController controller;
  private final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
  private final Shooter shooter;

  public RobotContainer() {
    shooter = new Shooter();
    controller = new CommandXboxController(0);
    configureBindings();
  }

  private void configureBindings() {
    drivetrain.setDefaultCommand(
        drivetrain.applyRequest(() -> drive
            .withVelocityX(-controller.getLeftY() * maxSpeed)
            .withVelocityY(-controller.getLeftX() * maxSpeed)
            .withRotationalRate(-controller.getRightX() * maxAngularRate)));

    final var idle = new SwerveRequest.Idle();
    RobotModeTriggers.disabled().whileTrue(
        drivetrain.applyRequest(() -> idle).ignoringDisable(true));

    controller.a().whileTrue(drivetrain.applyRequest(() -> brake));
    controller.b().and(() -> Math.hypot(controller.getLeftX(), controller.getLeftY()) > 0.1)
        .whileTrue(drivetrain.applyRequest(() -> point.withModuleDirection(
            new Rotation2d(-controller.getLeftY(), -controller.getLeftX()))));

    controller.back().and(controller.y()).whileTrue(drivetrain.sysIdDynamic(Direction.kForward));
    controller.back().and(controller.x()).whileTrue(drivetrain.sysIdDynamic(Direction.kReverse));
    controller.start().and(controller.y()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kForward));
    controller.start().and(controller.x()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kReverse));
    controller.leftBumper().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));
    drivetrain.registerTelemetry(logger::telemeterize);

    Trigger shootTrigger = controller.a();
    shootTrigger.onTrue(ShooterCommands.shoot(shooter));
    shootTrigger.onFalse(ShooterCommands.stop(shooter));

    Trigger reverseShootTrigger = controller.b();
    reverseShootTrigger.onTrue(ShooterCommands.reverse(shooter));
    reverseShootTrigger.onFalse(ShooterCommands.stop(shooter));
  }

  public Command getAutonomousCommand() {
    return Commands.print("No autonomous command configured");
  }
}
