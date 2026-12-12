package frc.robot;

import choreo.auto.AutoChooser;
import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;
import choreo.auto.AutoTrajectory;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.ShooterConstants;
import frc.robot.commands.ShooterCommands;

import static edu.wpi.first.units.Units.*;
import frc.robot.subsystems.*;

public class Autos {
  private final AutoFactory autoFactory;
  private AutoChooser chooser;

  public Autos(CommandSwerveDrivetrain swerve, Shooter shooter) {
    autoFactory = swerve.createAutoFactory();
    
    chooser = new AutoChooser();
    chooser.addRoutine("custom", () -> customAuto(swerve));
    // chooser.addRoutine("P1 Taxi", () -> P1Taxi(swerve));
    // chooser.addRoutine("P2 Taxi", () -> P2Taxi(swerve));
    chooser.addRoutine("Move", () -> P3Taxi(swerve));
    chooser.addRoutine("Oven", () -> P3Oven(shooter));
    chooser.addRoutine("Oven & Move", () -> P3OvenTaxi(swerve, shooter));

    SmartDashboard.putData("Auto", chooser);
  }

  public Command getCommandScheduler() {
    System.out.println("getCommandScheduler");
    return chooser.selectedCommandScheduler();
  }

  private AutoRoutine customAuto(CommandSwerveDrivetrain swerve) {
    System.out.println("customAuto");
    AutoRoutine routine = autoFactory.newRoutine("taxi");
    AutoTrajectory move = routine.trajectory("customAuto");

    routine.active().onTrue(Commands.sequence(move.resetOdometry(), move.cmd()));

    return routine;
  }

  public AutoRoutine P3Oven(Shooter shooter) {
    AutoRoutine routine = autoFactory.newRoutine("oven");

    routine.active().onTrue(Commands.sequence(
        ShooterCommands.startShooter(shooter), 
        Commands.waitSeconds(ShooterConstants.SHOOT_TIME),
        ShooterCommands.stopShooter(shooter)
    ));

    return routine;
  }

  // public AutoRoutine P1Taxi(CommandSwerveDrivetrain swerve) {
  //   AutoRoutine routine = autoFactory.newRoutine("taxi");
  //   AutoTrajectory move = routine.trajectory("P1Taxi");

  //   routine.active().onTrue(Commands.sequence(move.resetOdometry(), move.cmd()));

  //   return routine;
  // }

  // public AutoRoutine P2Taxi(CommandSwerveDrivetrain swerve) {
  //   AutoRoutine routine = autoFactory.newRoutine("taxi");
  //   AutoTrajectory move = routine.trajectory("P2Taxi");

  //   routine.active().onTrue(Commands.sequence(move.resetOdometry(), move.cmd()));

  //   return routine;
  // }

  public AutoRoutine P3Taxi(CommandSwerveDrivetrain swerve) {
    AutoRoutine routine = autoFactory.newRoutine("taxi");
    AutoTrajectory move = routine.trajectory("P3Taxi");

    routine.active().onTrue(Commands.sequence(move.resetOdometry(), move.cmd()));

    return routine;
  }

  public AutoRoutine P3OvenTaxi(CommandSwerveDrivetrain swerve, Shooter shooter) {
    AutoRoutine routine = autoFactory.newRoutine("taxi");
    AutoTrajectory move1 = routine.trajectory("P3Oven1");
    AutoTrajectory move2 = routine.trajectory("P3Oven2");

    routine.active().onTrue(Commands.sequence(
        move1.resetOdometry(), 
        move1.cmd()
    ));

    move1.done().onTrue(Commands.sequence(
        ShooterCommands.startShooter(shooter),
        Commands.waitSeconds(ShooterConstants.SHOOT_TIME),
        ShooterCommands.stopShooter(shooter),
        move2.cmd()
    ));

    return routine;
  }
}