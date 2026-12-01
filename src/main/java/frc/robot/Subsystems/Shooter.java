package frc.robot.Subsystems;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Volts;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Velocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.ShooterConstants;

@Logged
public class Shooter extends SubsystemBase{

    private SparkMax ShooterMotor;
    private SparkMaxConfig ShooterMotorConfig;
    private SparkClosedLoopController ShooterMotorController;

    private Voltage ShooterVoltage;
    private Current ShooterCurrent;
    private AngularVelocity ShooterVelocity;
    private AngularVelocity ShooterDesiredVelocity;

    public Shooter () {
        ShooterMotor = new SparkMax(ShooterConstants.MOTOR_ID, MotorType.kBrushless);

        ShooterMotorConfig = new SparkMaxConfig();
        ShooterMotorConfig.closedLoop.p(ShooterConstants.FLYWHEEL_PID.kp);
        ShooterMotorConfig.closedLoop.feedForward.kV(ShooterConstants.SHOOTER_FEEDFORWARD.kv);
        ShooterMotorConfig.smartCurrentLimit((int)ShooterConstants.CURRENT_LIMIT.in(Amps));
        
        ShooterMotor.configure(ShooterMotorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        ShooterMotorController = ShooterMotor.getClosedLoopController();

        ShooterVoltage = Volts.of(0);
        ShooterCurrent = Amps.of(0);
        ShooterVelocity = RPM.of(0);
        ShooterDesiredVelocity  = RPM.of(0);
    }
    @Logged
    public Voltage getShooterVoltage() { //logs the shooter's voltage (and current right below this method) to the advantagescope thingy
        return ShooterVoltage;
    }
    @Logged
    public Current getShooterCurrent() {
        return ShooterCurrent;
    }
    @Override
    public void periodic() {
        ShooterVoltage = Volts.of(ShooterMotor.getAppliedOutput() * ShooterMotor.getBusVoltage());
        ShooterVelocity = RPM.of(ShooterMotor.getEncoder().getVelocity());
        ShooterCurrent = Amps.of(ShooterMotor.getOutputCurrent());
        SmartDashboard.putNumber("Voltage", ShooterVoltage.in(Volts));
        SmartDashboard.putNumber("Velocity", ShooterVelocity.in(RPM));
        SmartDashboard.putNumber("Current", ShooterCurrent.in(Amps));

    }
    @Override
    public void simulationPeriodic() {
        ShooterVelocity = ShooterDesiredVelocity;
    }
    public boolean atTargetSpeed() {
        return Math.abs(ShooterVelocity.in(RPM)) > ShooterDesiredVelocity.in(RPM) - 10.0;
    }
    public Command setSpeedCommand(AngularVelocity TargetVelocity) {
        return Commands.runOnce (() -> {
            ShooterMotorController.setSetpoint(TargetVelocity.in(RPM), ControlType.kVelocity);
            ShooterDesiredVelocity = TargetVelocity;
        },this);
    }

}