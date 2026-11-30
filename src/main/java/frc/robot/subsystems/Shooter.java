package frc.robot.subsystems;

import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.wpilibj.drive.RobotDriveBase.MotorType;
import edu.wpi.first.wpilibj.motorcontrol.Spark;
import frc.lib.util.FeedforwardGains;
import frc.robot.Constants;
import frc.robot.Robot;
import frc.robot.ShooterSim;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Volts;

import org.opencv.dnn.Net;

//imports for simulators
import edu.wpi.first.wpilibj.RobotBase;
//import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
//import edu.wpi.first.networktables.GenericEntry;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.networktables.NetworkTableInstance;


import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.SparkBase.ControlType;
//import com.revrobotics.spark.SparkBase.ResetMode; This caused an error, solution was to put import com.revrobotics.ResetMode(6 lines above)
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkFlexConfig;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.epilogue.NotLogged;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;



@Logged
public class Shooter extends SubsystemBase{


    private final SparkFlex fixedMotor;
    private final SparkFlexConfig fixedMotorConfig;
    private SparkClosedLoopController fixedMotorController;


    private Voltage  fixedMotorVoltage;
    private AngularVelocity fixedMotorVelocity;
    private Current fixedMotorCurrent;
    private AngularVelocity fixedMotorSetpoint;
    private double currentFeedForwardkV;


    private ShooterSim shooterSim; 


    public Shooter() {
        fixedMotor = new SparkFlex(Constants.shooterConstants.MOTOR_ID, SparkLowLevel.MotorType.kBrushless);
        fixedMotorConfig = new SparkFlexConfig();
        fixedMotorConfig.closedLoop.feedForward.kV(Constants.shooterConstants.FIXEDMOTOR_FEEDFORWARD.kv);// Example of value, adjust as needed
        
        currentFeedForwardkV = Constants.shooterConstants.FIXEDMOTOR_FEEDFORWARD.kv;
        
        fixedMotorConfig.closedLoop.p(Constants.shooterConstants.FIXEDMOTOR_PID.kp);
        fixedMotorConfig.idleMode(IdleMode.kCoast);
        fixedMotorConfig.smartCurrentLimit((int) Constants.shooterConstants.FIXEDMOTOR_CURRENT_LIMIT.in(Amps));
        fixedMotorConfig.inverted(true); 
        fixedMotor.configure(fixedMotorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        shooterEnabled.setDefaultBoolean(false);

        fixedMotorController = fixedMotor.getClosedLoopController();


        fixedMotorVoltage = Volts.of(0); // Example voltage, adjust as needed
        fixedMotorVelocity = RPM.of(0); // Example velocity, adjust as needed
        fixedMotorCurrent = Amps.of(0); // Example current, adjust as needed
        fixedMotorSetpoint = RPM.of(0); // Example setpoint, adjust as needed

        if (RobotBase.isSimulation()) {
            shooterSim = new ShooterSim(fixedMotor);
        }
    
    }

    @Override
    public void periodic() {
        fixedMotorVoltage = Volts.of(fixedMotor.getAppliedOutput() * fixedMotor.getBusVoltage());
        fixedMotorVelocity = RPM.of(fixedMotor.getEncoder().getVelocity());
        fixedMotorCurrent = Amps.of(fixedMotor.getOutputCurrent());
        //fixedMotorSetpoint = RPM.of(fixedMotor.getSetpoint());    //on refrence sheet, there is no getSetpoint line
        //This code was for advantagescope
        /*if (RobotBase.isSimulation()){
            if (shooterToggle.getBoolean(false)) {
                fixedMotor.set(0.20);
            } else {
                fixedMotor.stopMotor();
            }

            }/*
             */
            //This code is for elastic


            //For button "Enabled", testing in simulator
            /*boolean enabled = shooterEnabled.getBoolean(false);
            if (RobotBase.isSimulation()) {
                if (enabled) {
                    fixedMotor.set(0.20);
                } else {
                    fixedMotor.stopMotor();
            }
        }
            /* */

        
            
            shooterTable.getEntry("TargetRPM").setDouble(fixedMotorSetpoint.in(RPM));
            shooterTable.getEntry("ActualRPM").setDouble(fixedMotorVelocity.in(RPM));
            shooterTable.getEntry("MotorCurrent").setDouble(fixedMotorCurrent.in(Amps));
            shooterTable.getEntry("MotorVoltage").setDouble(fixedMotorVoltage.in(Volts));
            shooterTable.getEntry("AtSpeed").setBoolean(atSpeed());
            shooterTable.getEntry("CurrentKvFeedForward").setDouble(currentFeedForwardkV);
    }
    

    public void simulationPeriodic() {
        // This method will be called once per scheduler run during simulation
    if (shooterSim != null) {

        shooterSim.update();

        shooterTable.getEntry("SimulatedFlywheelRPM")
            .setDouble(shooterSim.getFlywheelRPM());

        shooterTable.getEntry("SimulatedMotorCurrent")
            .setDouble(shooterSim.getMotorCurrent());

    }

        //fixedMotorVelocity = fixedMotorSetpoint; Not using, but in refrense code
    }

    private void shoot(AngularVelocity fixedMotorVelocity) {
        fixedMotorController.setSetpoint(fixedMotorVelocity.in(RPM), ControlType.kVelocity);
        fixedMotorSetpoint = fixedMotorVelocity;
    }

    public boolean atSpeed(){
        return fixedMotorVelocity.in(RPM) > fixedMotorSetpoint.in(RPM) - 20;
    }

    public Command setVelocityCommand(AngularVelocity fixedMotorVelocity) {
        return Commands.runOnce(() -> shoot(fixedMotorVelocity), this);
    }
    //Down below for simulators

    /*private final GenericEntry shooterToggle = Shuffleboard.getTab("Shooter")
        .add("Shooter ON/OFF", false)
        .withWidget("Toggle Button")
        .getEntry();
*/
    private final NetworkTable shooterTable = NetworkTableInstance.getDefault().getTable("Shooter");
    private final NetworkTableEntry shooterEnabled = shooterTable.getEntry("Enabled");

    public Command stopShootCommand() {

        System.out.println("in stop shoot");

        return Commands.runOnce (() -> {
            fixedMotorSetpoint = RPM.of(0);
            fixedMotor.stopMotor();
        }, this);
    }

    public Command updateFeedForward() {

        System.out.println("kv = " + Double.toString( currentFeedForwardkV)); 

        return Commands.runOnce (() -> {
            double ffKv = 0.0005;
            currentFeedForwardkV += ffKv;
            fixedMotorConfig.closedLoop.feedForward.kV(currentFeedForwardkV);
            fixedMotor.configure(fixedMotorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
            
        }, this);
    }
    
    public Command minusUpdateFeedForward() {
        return Commands.runOnce (() -> {
            double minusffKv = -0.0005;
            currentFeedForwardkV += minusffKv;
            fixedMotorConfig.closedLoop.feedForward.kV(currentFeedForwardkV);
            fixedMotor.configure(fixedMotorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        }, this);
    }

    }