package frc.robot.subsystems.shooter;

import org.littletonrobotics.junction.AutoLog;

public interface ShooterIO {
  @AutoLog
  public static class ShooterIOInputs {
    // Top flywheel pair (2 NEO Vortex, leader values reported)
    public boolean topConnected = false;
    public double topVelocityRotPerSec = 0.0;
    public double topAppliedVolts = 0.0;
    public double topCurrentAmps = 0.0;

    // Bottom flywheel pair (2 NEO Vortex, leader values reported)
    public boolean bottomConnected = false;
    public double bottomVelocityRotPerSec = 0.0;
    public double bottomAppliedVolts = 0.0;
    public double bottomCurrentAmps = 0.0;
  }

  /** Updates the set of loggable inputs. */
  public default void updateInputs(ShooterIOInputs inputs) {}

  /** Run the top flywheel pair at the specified voltage. */
  public default void setTopVoltage(double volts) {}

  /** Run the bottom flywheel pair at the specified voltage. */
  public default void setBottomVoltage(double volts) {}
}
