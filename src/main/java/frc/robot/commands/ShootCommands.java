package frc.robot.commands;

import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.IndexerConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.subsystems.*;

public class shootCommands {
    public static Command shoot(Shooter shooter) {
        return Commands.sequence(
            shooter.setVelocityCommand(ShooterConstants.FLYWHEEL_RPM, RPM.of(0)),
            Commands.waitUntil(shooter::atSpeed));
    }

    public static Command stop(Shooter shooter) {
        return Commands(
            shooter.setVelocityCommand(Units.RPM.of(0), Units.RPM.of(0)));
        
    }
    


}