package frc.robot.constants;

/** Tuning constants for the roller floor. CAN IDs are in {@link DeviceConstants}. */
public final class RollerFloorConstants {

  // Gear ratio: 1:3 (3 motor rotations per 1 output rotation)
  public static final double GEAR_RATIO = 3.0;

  // Voltage commands
  public static final double FORWARD_VOLTS = 6.0; // TODO: tune
  public static final double REVERSE_VOLTS = -6.0; // TODO: tune

  // Current limit
  public static final double STATOR_CURRENT_LIMIT_AMPS = 60.0;
}
