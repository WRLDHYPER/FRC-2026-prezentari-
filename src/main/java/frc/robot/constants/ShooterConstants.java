package frc.robot.constants;

/** Tuning constants for the shooter. CAN IDs are in {@link DeviceConstants}. */
public final class ShooterConstants {

  public static final double SHOOT_VOLTS = 6.0;

  // Current limit
  public static final double STATOR_CURRENT_LIMIT_AMPS = 100.0;
  public static final double FREE_SPEED_RPM = 5800;

  // Velocity PID gains for TalonFX closed-loop (slot 0)
  public static final double VELOCITY_KP = 0.615;
  public static final double VELOCITY_KI = 0.07;
  public static final double VELOCITY_KD = 0.0;
  public static final double VELOCITY_KS = 0.27; // static friction (V)
  public static final double VELOCITY_KV = 12.0 / (FREE_SPEED_RPM / 60); // 12 V / free_speed_rps
  public static final double VELOCITY_KA = 0.0; // acceleration feedforward
}
