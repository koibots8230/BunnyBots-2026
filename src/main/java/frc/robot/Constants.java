package frc.robot;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecondPerSecond;
import static edu.wpi.first.units.Units.Volts;

import static edu.wpi.first.units.Units.Amps;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.util.PIDGains;
import frc.lib.util.FeedforwardGains;





public final class Constants {
  public static final class ShooterConstants {
    public static final double FLYWHEEL_RPM = 3000;
    public static final double REVERSE_SHOOTER_RPM = -3000;
    public static final int CURRENT_LIMIT_AMPS = 60;
    
    public static final double KP = 0.00007;
    public static final double KV = 0.00185;
    public static final PIDGains FLYWHEEL_PID = new PIDGains.Builder().kp(0.00055).build();
    public static final FeedforwardGains FLYWHEEL_FEEDFORWARD =
      new FeedforwardGains.Builder().kv(0.0019).build();
      

        //all placeholders for simulation

        public static final double GEAR_RATIO = 1.0;

        public static final double FLYWHEEL_MOI = 0.0040;

        public static final double SIMULATION_DT = 0.020;

        public static final double FLYWHEEL_DAMPING = 0.00015;

        public static final double FLYWHEEL_DRAG = 0.00000001;

        public static final double FLYWHEEL_BEAR_FRICTION = 0.1;

        public static final double FLYWHEEL_VISCOUS_DRAG  = 0.00001;

        public static final double FLYWHEEL_AERO_DRAG  = 0.0000001;

        public static final int MOTOR_ID = 20;

    }

    //public static final String FIXEDMOTOR_FEEDFORWARD = null;
    //public static final String FIXEDMOTOR_CURRENT_LIMIT = null;
}
