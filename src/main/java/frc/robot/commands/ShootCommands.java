package frc.robot.commands;

import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.ShooterConstants;
import frc.robot.subsystems.*;

public class ShootCommands {
    public static Command start(Shooter shooter) {
        return Commands.sequence(
            shooter.setVelocityCommand(RPM.of(ShooterConstants.FLYWHEEL_RPM)),
            Commands.waitUntil(shooter::atSpeed));
    }
    //Lets the motor spin down by setting its target speed to zero.
    public static Command stop(Shooter shooter) {
        return shooter.setVelocityCommand(RPM.of(0));
        
    }

}