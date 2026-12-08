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
import edu.wpi.first.epilogue.NotLogged;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.ShooterConstants;

@Logged
public class Shooter extends SubsystemBase{

    @NotLogged private SparkMax ShooterMotor;
    @NotLogged private SparkMaxConfig ShooterMotorConfig;
    @NotLogged private SparkClosedLoopController ShooterMotorController;

    private Voltage ShooterVoltage;
    private Current ShooterCurrent;
    private AngularVelocity ShooterVelocity;
    private AngularVelocity ShooterDesiredVelocity;

    public Shooter () {
        ShooterMotor = new SparkMax(ShooterConstants.MOTOR_ID, MotorType.kBrushless);

        ShooterMotorConfig = new SparkMaxConfig();
        ShooterMotorConfig.closedLoop.p(ShooterConstants.SHOOTER_PID.kp);
        ShooterMotorConfig.closedLoop.feedForward.kV(ShooterConstants.SHOOTER_FEEDFORWARD.kv);
        ShooterMotorConfig.smartCurrentLimit((int)ShooterConstants.CURRENT_LIMIT.in(Amps));
        
        ShooterMotor.configure(ShooterMotorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        ShooterMotorController = ShooterMotor.getClosedLoopController();

        ShooterVoltage = Volts.of(0);
        ShooterCurrent = Amps.of(0);
        ShooterVelocity = RPM.of(0);
        ShooterDesiredVelocity  = RPM.of(0);
    }
    @Override
    public void periodic() {
        ShooterVoltage = Volts.of(ShooterMotor.getAppliedOutput() * ShooterMotor.getBusVoltage());
        ShooterVelocity = RPM.of(ShooterMotor.getEncoder().getVelocity());
        ShooterCurrent = Amps.of(ShooterMotor.getOutputCurrent());

    }
    @Override
    public void simulationPeriodic() {
        ShooterVelocity = ShooterDesiredVelocity;
        System.out.println("Desired:" + ShooterDesiredVelocity);
        System.out.println("Real: " + ShooterVelocity);
    }
    public boolean atTargetSpeed() {
        return Math.abs(ShooterVelocity.in(RPM)) > ShooterDesiredVelocity.in(RPM) - 10.0;
    }
    public void setSpeed(AngularVelocity velocity){
            ShooterMotorController.setSetpoint(velocity.in(RPM), ControlType.kVelocity);
            ShooterDesiredVelocity = velocity; 
            
    }

    public Command setSpeedCommand(AngularVelocity TargetVelocity) {
        return Commands.runOnce (() -> {
            setSpeed(TargetVelocity);
        },this);
    }

}