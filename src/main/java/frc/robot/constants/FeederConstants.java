package frc.robot.constants;

/** Tuning constants for the feeder. CAN IDs are in {@link DeviceConstants}. */
public final class FeederConstants {

  // Gear ratio: 1:3 final drive (3 motor rotations per 1 output rotation)
  public static final double GEAR_RATIO = 3.0;

  // Voltage commands
  public static final double FORWARD_VOLTS = 8.0; // TODO: tune
  public static final double REVERSE_VOLTS = -4.0; // TODO: tune

  // Current limit
  public static final double STATOR_CURRENT_LIMIT_AMPS = 40.0;
}
