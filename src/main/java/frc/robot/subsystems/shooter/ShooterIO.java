package frc.robot.subsystems.shooter;

import org.littletonrobotics.junction.AutoLog;

public interface ShooterIO {
  @AutoLog
  public static class ShooterIOInputs {
    public boolean connected = false;
    public double velocityRotPerSec = 0.0;
    public double appliedVolts = 0.0;
    public double currentAmps = 0.0;
  }

  /** Updates the set of loggable inputs. */
  public default void updateInputs(ShooterIOInputs inputs) {}

  /** Run all four motors at the specified voltage. */
  public default void setVoltage(double volts) {}

  /**
   * Enable or disable projectile firing in simulation. Only meaningful in ShooterIOSim — real and
   * replay implementations ignore this call. When disabled the shooter can spin freely but will not
   * launch fuel, preventing premature shots before the robot is aimed or after the command ends.
   */
  public default void setFiringEnabled(boolean enabled) {}
}
