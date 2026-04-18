package frc.robot.subsystems.rollerfloor;

import org.littletonrobotics.junction.AutoLog;

public interface RollerFloorIO {
  @AutoLog
  public static class RollerFloorIOInputs {
    public boolean connected = false;
    public double velocityRotPerSec = 0.0;
    public double appliedVolts = 0.0;
    public double currentAmps = 0.0;
  }

  /** Updates the set of loggable inputs. */
  public default void updateInputs(RollerFloorIOInputs inputs) {}

  /** Run the roller motor at the specified voltage. */
  public default void setVoltage(double volts) {}
}
