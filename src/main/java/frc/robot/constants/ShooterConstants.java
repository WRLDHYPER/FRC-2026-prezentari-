package frc.robot.constants;

/** Tuning constants for the shooter. CAN IDs are in {@link DeviceConstants}. */
public final class ShooterConstants {

  public static final double SHOOT_VOLTS = 6.0; // TODO: tune per distance

  // Current limit
  public static final double CURRENT_LIMIT_AMPS = 80.0;

  // NEO Vortex free speed at 12 V — used for velocity feedforward calculation
  public static final double FREE_SPEED_RPM = 6784.0;

  // Velocity PID gains for SparkFlex closed-loop (slot 0) — TODO: tune on real robot
  public static final double VELOCITY_KP = 0.0009;
  public static final double VELOCITY_KI = 0.000000005;
  public static final double VELOCITY_KD = 0.07;
  // Feedforward gain in V/RPM: 12 V at free speed so the motor runs open-loop at free speed
  public static final double VELOCITY_KV = 12.0 / FREE_SPEED_RPM;

  // UVW (hall-effect) encoder velocity filter — NEO Vortex uses UVW, NOT quadrature.
  // Default is period=32ms + depth=8 → 256ms total window (~128ms phase lag): far too slow
  // for flywheel PID feedback. Reduced to the minimum period (8ms) and depth=2 so the
  // total window is 16ms (~8ms lag) — a 16× improvement.
  // See:
  // https://www.chiefdelphi.com/t/psa-rev-spark-default-velocity-filtering-is-still-really-bad-for-flywheels/514567
  public static final int VELOCITY_MEASUREMENT_PERIOD_MS = 8; // minimum allowed: 8ms
  public static final int VELOCITY_AVERAGE_DEPTH = 2; // valid values: 1, 2, 4, 8
}
