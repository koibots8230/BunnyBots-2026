package frc.robot.commands;

import choreo.auto.AutoChooser;
import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;
import choreo.auto.AutoTrajectory;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.ShooterConstants;
import frc.robot.commands.*;
import frc.robot.subsystems.*;

public class Autos {
  private final AutoFactory autoFactory;
  private AutoChooser chooser;

  Autos(
    CommandSwerveDrivetrain swerve,
    Shooter shooter
  ) {
    autoFactory = new AutoFactory(
      swerve::getEstimatedPosition,
      swerve::setOdometry,
      swerve::followTrajectory,
      true,
      swerve
    );
    
    chooser = new AutoChooser();
    chooser.addRoutine("sample auto", () -> sampleAuto(shooter, indexer));
  }

  public Command getCommandScheduler() {
    return chooser.selectedCommandScheduler();
  }

  private AutoRoutine sampleAuto(CommandSwerveDrivetrain drivetrain) {
    AutoRoutine routine = autoFactory.newRoutine("taxi");
    AutoTrajectory move = routine.trajectory("sampleAuto");

    routine.active().onTrue(Commands.sequence(move.resetOdometry(), move.cmd()));

    return routine;
  }

  public AutoRoutine P1Taxi(CommandSwerveDrivetrain drivetrain) {
    AutoRoutine routine = autoFactory.newRoutine("taxi");
    AutoTrajectory move = routine.trajectory("P1Taxi");

    routine.active().onTrue(Commands.sequence(move.resetOdometry(), move.cmd()));

    return routine;
  }

  public AutoRoutine P2Taxi(CommandSwerveDrivetrain drivetrain) {
    AutoRoutine routine = autoFactory.newRoutine("taxi");
    AutoTrajectory move = routine.trajectory("P2Taxi");

    routine.active().onTrue(Commands.sequence(move.resetOdometry(), move.cmd()));

    return routine;
  }

  public AutoRoutine P3Taxi(CommandSwerveDrivetrain drivetrain) {
    AutoRoutine routine = autoFactory.newRoutine("taxi");
    AutoTrajectory move = routine.trajectory("P3Taxi");

    routine.active().onTrue(Commands.sequence(move.resetOdometry(), move.cmd()));

    return routine;
  }

  public AutoRoutine P3Oven(CommandSwerveDrivetrain drivetrain, Shooter shooter) {
    AutoRoutine routine = autoFactory.newRoutine("taxi");
    AutoTrajectory move1 = routine.trajectory("P3Oven-1");
    AutoTrajectory move2 = routine.trajectory("P3Oven-2");

    routine.active().onTrue(Commands.sequence(
        move1.resetOdometry(), 
        move1.cmd(), 
        shooter.setVelocityCommand(ShooterConstants.FLYWHEEL_RPM), 
        Commands.waitSeconds(AutoConstants.SHOOT_TIME),
        shooter.setVelocityCommand(0),
        move2.cmd()
    ));

    return routine;
  }

}