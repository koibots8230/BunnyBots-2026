package frc.robot.commands;

import choreo.auto.AutoChooser;
import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;
import choreo.auto.AutoTrajectory;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import frc.robot.Robot;
import frc.robot.Constants.ShooterConstants;
import static edu.wpi.first.units.Units.*;
import frc.robot.commands.*;
import frc.robot.subsystems.*;

public class Autos {
  private final AutoFactory autoFactory;
  private AutoChooser chooser;

  public Autos(
    CommandSwerveDrivetrain swerve,
    Shooter shooter
  ) {
    autoFactory = swerve.createAutoFactory();
    
    chooser = new AutoChooser();
    chooser.addRoutine("sample auto", () -> sampleAuto(swerve));
    chooser.addRoutine("P1 Taxi", () -> P1Taxi(swerve));
    chooser.addRoutine("P2 Taxi", () -> P2Taxi(swerve));
    chooser.addRoutine("P3 Taxi", () -> P3Taxi(swerve));
    chooser.addRoutine("P3 Oven", () -> P3Oven(swerve, shooter));

    SmartDashboard.putData("Auto", chooser);
    RobotModeTriggers.autonomous().onTrue(chooser.selectedCommandScheduler());
  }

  public Command getCommandScheduler() {
    return chooser.selectedCommandScheduler();
  }

  private AutoRoutine sampleAuto(CommandSwerveDrivetrain swerve) {
    AutoRoutine routine = autoFactory.newRoutine("taxi");
    AutoTrajectory move = routine.trajectory("sampleAuto");

    routine.active().onTrue(Commands.sequence(move.resetOdometry(), move.cmd()));

    return routine;
  }

  public AutoRoutine P1Taxi(CommandSwerveDrivetrain swerve) {
    AutoRoutine routine = autoFactory.newRoutine("taxi");
    AutoTrajectory move = routine.trajectory("P1Taxi");

    routine.active().onTrue(Commands.sequence(move.resetOdometry(), move.cmd()));

    return routine;
  }

  public AutoRoutine P2Taxi(CommandSwerveDrivetrain swerve) {
    AutoRoutine routine = autoFactory.newRoutine("taxi");
    AutoTrajectory move = routine.trajectory("P2Taxi");

    routine.active().onTrue(Commands.sequence(move.resetOdometry(), move.cmd()));

    return routine;
  }

  public AutoRoutine P3Taxi(CommandSwerveDrivetrain swerve) {
    AutoRoutine routine = autoFactory.newRoutine("taxi");
    AutoTrajectory move = routine.trajectory("P3Taxi");

    routine.active().onTrue(Commands.sequence(move.resetOdometry(), move.cmd()));

    return routine;
  }

  public AutoRoutine P3Oven(CommandSwerveDrivetrain swerve, Shooter shooter) {
    AutoRoutine routine = autoFactory.newRoutine("taxi");
    AutoTrajectory move1 = routine.trajectory("P3Oven-1");
    AutoTrajectory move2 = routine.trajectory("P3Oven-2");

    routine.active().onTrue(Commands.sequence(
        move1.resetOdometry(), 
        move1.cmd()
    ));

    move1.done().onTrue(Commands.sequence(
        shooter.setVelocityCommand(RPM.of(ShooterConstants.FLYWHEEL_RPM)), 
        Commands.waitSeconds(ShooterConstants.SHOOT_TIME),
        shooter.setVelocityCommand(RPM.of(0)),
        move2.cmd()
    ));

    return routine;
  }

}