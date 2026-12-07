package frc.robot;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;

import frc.lib.util.FeedForwardGains;
import frc.lib.util.PIDGains;

public class Constants {
    public class ShooterConstants {
        public static final AngularVelocity SHOOTER_SPEED = RPM.of(1000);

        public static final AngularVelocity SHOOTER_REVERSE_SPEED = RPM.of(-1000);

        public static final Current CURRENT_LIMIT = Amps.of(80);

        public static final FeedForwardGains SHOOTER_FEEDFORWARD = new FeedForwardGains.Builder().kv(0.0019).build();
        
        public static final int MOTOR_ID = 20;

        public static final PIDGains FLYWHEEL_PID = new PIDGains.Builder().kp(0.00055).build();
    }
}