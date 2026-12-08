package frc.robot;

import frc.lib.util.FeedforwardGains;
import frc.lib.util.PIDGains;

public final class Constants {
  public static final class ShooterConstants {
    public static final AngularVelocity SHOOTER_SPEED = RPM.of(3000);
    public static final AngularVelocity SHOOTER_REVERSE_SPEED = RPM.of(-3000);
    public static final Current CURRENT_LIMIT = Amps.of(60);
    
    public static final FeedForwardGains SHOOTER_FEEDFORWARD = new FeedForwardGains.Builder().kv(0.0019).build();
    public static final PIDGains SHOOTER_PID = new PIDGains.Builder().kp(0.00055).build();
    public static final int MOTOR_ID = 20;
  }
}
