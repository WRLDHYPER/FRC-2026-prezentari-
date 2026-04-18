package frc.robot.subsystems.hood;

import org.littletonrobotics.junction.AutoLog;

public interface HoodIO {
  @AutoLog
  public static class HoodIOInputs {
    // Position in hood mechanism rotations, accounts for full 32.6:1 reduction
    public boolean connected = false;
    public double positionRotations = 0.0;
    public double velocityRotPerSec = 0.0;
    public double appliedVolts = 0.0;
    public double currentAmps = 0.0;
  }

  /** Updates the set of loggable inputs. */
  public default void updateInputs(HoodIOInputs inputs) {}

  /** Run hood to a position using MotionMagic (mechanism rotations). */
  public default void setPosition(double positionRotations) {}

  /** Run hood open loop at the specified voltage. */
  public default void setVoltage(double volts) {}
}
