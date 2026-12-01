package frc.lib.util;
//illegalargumentexception immediately stops the current method if an illegal value is passed
public class PIDGains {

  public final double kp;
  public final double ki;
  public final double kd;
  public final double kf;

  protected PIDGains(Builder builder) {
    this.kp = builder.kp;
    this.ki = builder.ki;
    this.kd = builder.kd;
    this.kf = builder.kf;
  }

  public static class Builder {
    public double kp = 0.0;
    public double ki = 0.0;
    public double kd = 0.0;
    public double kf = 0.0;

    public Builder kp(double kp) {
      if (kp < 0.0) throw new IllegalArgumentException();
      this.kp = kp;
      return this;
    }

    public Builder ki(double ki) {
      if (ki < 0.0) throw new IllegalArgumentException();
      this.ki = ki;
      return this;
    }

    public Builder kd(double kd) {
      if (kd < 0.0) throw new IllegalArgumentException();
      this.kd = kd;
      return this;
    }

    public Builder kf(double kf) {
      if (kf < 0.0) throw new IllegalArgumentException();
      this.kf = kf;
      return this;
    }

    public PIDGains build() {
      return new PIDGains(this);
    }
  }
}