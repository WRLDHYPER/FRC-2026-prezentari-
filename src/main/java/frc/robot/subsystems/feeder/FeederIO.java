package frc.robot.subsystems.feeder;

import org.littletonrobotics.junction.AutoLog;

public interface FeederIO {
  @AutoLog
  public static class FeederIOInputs {
    public boolean leadConnected = false;
    public boolean followerConnected = false;
    public double velocityRotPerSec = 0.0;
    public double leadAppliedVolts = 0.0;
    public double leadCurrentAmps = 0.0;
    public double followerCurrentAmps = 0.0;
  }

  // Updates the set of loggable inputs.
  public default void updateInputs(FeederIOInputs inputs) {}

  // Run both feeder motors at the specified voltage.
  public default void setVoltage(double volts) {}
}
