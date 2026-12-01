package frc.robot.commands;

import choreo.auto.AutoChooser;
import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;
import choreo.auto.AutoTrajectory;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.commands.*;
import frc.robot.subsystems.*;

public class Autos {
  private final AutoFactory autoFactory;
  private AutoChooser chooser;

  Autos(
    Swerve swerve,
    Shooter shooter,
    Indexer indexer
  ) {
    autoFactory = new AutoFactory(
      swerve::getEstimatedPosition,
      swerve::setOdometry,
      swerve::followTrajectory,
      true,
      swerve
    );
    
    chooser = new AutoChooser();
    chooser.addRoutine("P1_Taxi", () -> P1_Taxi(shooter, indexer));
  }

  public Command getCommandScheduler() {
    return chooser.selectedCommandScheduler();
  }

   private AutoRoutine sampleAuto(Shooter shooter, Indexer indexer) {
     AutoRoutine routine = autoFactory.newRoutine("taxi_P1");
     AutoTrajectory move = routine.trajectory("Taxi_P1");

     routine.active().onTrue(Commands.sequence(move.resetOdometry(), move.cmd()));

     return routine;
   }

}