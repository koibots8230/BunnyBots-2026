package frc.robot.commands;

import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Subsystems.*;
import frc.robot.Constants.ShooterConstants;


public class ShooterCommands {
    public static Command shoot(Shooter shooter){
        return Commands.sequence(
            shooter.setSpeedCommand(ShooterConstants.SHOOTER_SPEED)
        );
    }
    public static Command reverse(Shooter shooter) {
        return Commands.sequence(
            shooter.setSpeedCommand( (ShooterConstants.SHOOTER_REVERSE_SPEED))
        );
    }
    public static Command stop(Shooter shooter) {
        return Commands.sequence(
            shooter.setSpeedCommand(Units.RPM.of(0))
        );
    }
}