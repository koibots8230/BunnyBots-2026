
package frc.robot;

import com.revrobotics.sim.SparkFlexSim;
import com.revrobotics.spark.SparkFlex;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;

import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.simulation.BatterySim;


public class ShooterSim {

    // One NEO Vortex motor
    private final DCMotor motorModel =
        DCMotor.getNeoVortex(1);

    // REV Spark Flex simulation
    private final SparkFlexSim motorSim;

    private double flywheelVelocityRadPerSec = 0.0;

    // WPILib flywheel physics model
    private final FlywheelSim flywheelSim;

    public ShooterSim(SparkFlex motor) {

        motorSim = new SparkFlexSim(
            motor,
            motorModel
        );

        flywheelSim = new FlywheelSim(
            LinearSystemId.createFlywheelSystem(
                motorModel,
                Constants.ShooterConstants.FLYWHEEL_MOI,
                Constants.ShooterConstants.GEAR_RATIO
            ),
            motorModel
        );
    }

    public void update() {

        double batteryVoltage =
            RoboRioSim.getVInVoltage();

        double dt = Constants.ShooterConstants.SIMULATION_DT;

        // Get voltage applied by the simulated Spark Flex
        double motorVoltage =
            motorSim.getAppliedOutput() * batteryVoltage;

        double motorCurrent = motorSim.getMotorCurrent();

        /* if (Math.abs(motorVoltage) < 0.01) {
            motorCurrent = 0.0;

        } else {
            motorCurrent = motorModel.getCurrent(motorVelocityRadPerSec, motorVoltage);
            motorCurrent = Math.max(-40.0, 
                Math.min(40.0, motorCurrent));//This limits the amount of amps, before inf, now 40 amps
        }
                /* */

        double motorTorque = motorModel.getTorque(motorCurrent); // calculates the torque of motor

        double flywheelTorque = motorTorque * Constants.ShooterConstants.GEAR_RATIO;

        double velocity = flywheelVelocityRadPerSec;

        double bearingTorque = Constants.ShooterConstants.FLYWHEEL_BEAR_FRICTION;

        double viscousTorque = Constants.ShooterConstants.FLYWHEEL_VISCOUS_DRAG * velocity;

        double aerodynamicTorque = Constants.ShooterConstants.FLYWHEEL_AERO_DRAG * velocity * Math.abs(velocity);

        double resistanceTorque = 0.0;

        if (Math.abs(velocity) > 0.01) {
            resistanceTorque =
                Math.copySign(bearingTorque, velocity)
                + viscousTorque
                + aerodynamicTorque; 
        }

        double netTorque = flywheelTorque - resistanceTorque;

        double acceleration = netTorque / Constants.ShooterConstants.FLYWHEEL_MOI;

        flywheelVelocityRadPerSec += acceleration * dt;

        if (flywheelVelocityRadPerSec < 0.0) {
            flywheelVelocityRadPerSec = 0.0;
        }

        double motorRPM = 
            flywheelVelocityRadPerSec
            * 60 / (2.0 * Math.PI)
            * Constants.ShooterConstants.GEAR_RATIO;




        // Apply voltage to the flywheel physics model
        flywheelSim.setInputVoltage(motorVoltage);

        // Advance simulation by 20 milliseconds
        flywheelSim.update(
            Constants.ShooterConstants.SIMULATION_DT
        );

        // Update Spark Flex simulation and encoder
        motorSim.iterate(
            motorRPM,
            batteryVoltage,
            dt
        );

        // Estimate battery voltage under motor load
        RoboRioSim.setVInVoltage(
            BatterySim.calculateDefaultBatteryLoadedVoltage(
                Math.max(0.0, motorCurrent)));

        // TTH: update sim

        SmartDashboard.putNumber("Shooter/Applied Output", motorSim.getAppliedOutput());

        SmartDashboard.putNumber("Shooter/MotorVoltageInput",motorVoltage);

        SmartDashboard.putNumber("Shooter/FlywheelRPM",flywheelSim.getAngularVelocityRPM());

        SmartDashboard.putNumber("Shooter/Acceleration",flywheelSim.getAngularAccelerationRadPerSecSq());

        SmartDashboard.putNumber("Shooter/PhysicsCurrent", motorCurrent);

        SmartDashboard.putNumber("Shooter/SparkCurrent", motorSim.getMotorCurrent());

        SmartDashboard.putNumber("Shooter/BatteryVoltage", RoboRioSim.getVInVoltage());

        SmartDashboard.putNumber("Shooter/ResistenceTorque", resistanceTorque);



    }

    public double getFlywheelRPM() {
        return flywheelVelocityRadPerSec * 60 / (2.0 * Math.PI);
    }

    public double getMotorCurrent() {
        return motorSim.getMotorCurrent();
    }

    public double getReverseFlywheelRPM() {
        return (flywheelVelocityRadPerSec * 60 / (2.0 * Math.PI)* -1);
    }
}
