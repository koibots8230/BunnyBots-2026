package frc.robot.commands;

import choreo.auto.AutoChooser;
import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;
import choreo.auto.AutoTrajectory;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.commands.subsystems.*;
import frc.robot.commands.subsystems.commands.*;

public class Autos {
  private final AutoFactory autoFactory;
  private AutoChooser chooser;

  Autos(Swerve swerve, Shooter shooter) {
    autoFactory = new AutoFactory(
      swerve::getEstimatedPosition,
      swerve::setOdometry,
      swerve::followTrajectory,
      true,
      swerve
    );
    
    chooser = new AutoChooser();
    chooser.addRoutine("P3_Taxi", () -> P3_Taxi(swerve));
  }

  public Command getCommandScheduler() {
    return chooser.selectedCommandScheduler();
  }

  // private AutoRoutine sampleAuto(Shooter shooter, Indexer indexer) {
  //   AutoRoutine routine = autoFactory.newRoutine("taxi");
  //   AutoTrajectory move = routine.trajectory("sampleAuto");

  //   routine.active().onTrue(Commands.sequence(move.resetOdometry(), move.cmd()));

  //   return routine;
  // }
  private AutoRoutine P3_Taxi(Swerve swerve)

}