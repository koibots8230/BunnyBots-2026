package frc.lib.util; //note to self: the "this" keyword refers to the current object

public class FeedForwardGains {

  public final double ks;
  public final double kv;
  public final double ka;
  public final double kg;

  protected FeedForwardGains(Builder builder) {
    this.ks = builder.ks;
    this.kv = builder.kv;
    this.ka = builder.ka;
    this.kg = builder.kg;
  }

  public static class Builder {
    public double ks = 0.0;
    public double kv = 0.0;
    public double ka = 0.0;
    public double kg = 0.0;

    public Builder ks(double ks) {
      if (ks < 0.0) throw new IllegalArgumentException();
      this.ks = ks;
      return this;
    }

    public Builder kv(double kv) {
      if (kv < 0.0) throw new IllegalArgumentException();
      this.kv = kv;
      return this;
    }

    public Builder ka(double ka) {
      if (ka < 0.0) throw new IllegalArgumentException();
      this.ka = ka;
      return this;
    }

    public Builder kg(double kg) {
      if (kg < 0.0) throw new IllegalArgumentException();
      this.kg = kg;
      return this;
    }

    public FeedForwardGains build() {
      return new FeedForwardGains(this);
    }
  }
}