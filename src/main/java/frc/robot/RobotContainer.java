// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Subsystems.Shooter;
import frc.robot.commands.ShooterCommands;

@Logged
public class RobotContainer {
  private final Shooter shooter;
  private final CommandXboxController controller;
  public RobotContainer() {

    shooter = new Shooter();
    controller = new CommandXboxController(0);

    configureBindings();
  }

  private void configureBindings() {
    //the commented out left and right trigger axis lines of code will be used in the actual robot the a() and b() are for simulating on keyboard


    //Trigger shootTrigger = new Trigger(() -> controller.getLeftTriggerAxis() > 0.15);
    Trigger shootTrigger = new Trigger(() -> controller.a());
    shootTrigger.onTrue(ShooterCommands.shoot(shooter));
    shootTrigger.onFalse(ShooterCommands.stop(shooter));
    //Trigger reverseShootTrigger = new Trigger(() -> controller.getRightTriggerAxis() > 0.15);
    Trigger shootTrigger = new Trigger(() -> controller.b());
    reverseShootTrigger.onTrue(ShooterCommands.reverse(shooter));
    reverseShootTrigger.onFalse(ShooterCommands.stop(shooter));
    controller.a().onTrue(ShooterCommands.shoot)
  }
  public Command getAutonomousCommand() {
    return Commands.print("No autonomous command configured");
  }
}
