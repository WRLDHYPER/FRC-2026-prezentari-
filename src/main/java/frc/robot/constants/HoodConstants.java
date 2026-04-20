package frc.robot.constants;

/** Tuning constants for the hood. CAN IDs are in {@link DeviceConstants}. */
public final class HoodConstants {

  // Gear ratio: motor -> driving gear: 3:1
  public static final double TOTAL_GEAR_RATIO = 3.0;

  // Angle limits in hood mechanism (driving gear) rotations
  // 0.0 = fully stowed; 1.4 = max elevation
  public static final double MIN_ANGLE_ROTATIONS = 0.0;
  public static final double MAX_ANGLE_ROTATIONS = 1.4;
  public static final double AT_GOAL_TOLERANCE_ROTATIONS = 0.005;

  // MotionMagic PID (Slot 0) — mockup estimates, tune on real robot
  public static final double KP = 400.0; // TODO: tune
  public static final double KI = 0.0;
  public static final double KD = 5.0; // TODO: tune
  public static final double KS = 0.30; // TODO: tune (static friction, V)
  public static final double KV = 0.15; // TODO: tune (V·s/rot)
  public static final double KA = 0.0; // TODO: tune (acceleration feedforward)
  // MotionMagic profile in hood mechanism rot/s and rot/s²
  public static final double MOTION_MAGIC_CRUISE_VELOCITY = 1.0; // TODO: tune
  public static final double MOTION_MAGIC_ACCELERATION = 5.0; // TODO: tune

  // Current limit
  public static final double STATOR_CURRENT_LIMIT_AMPS = 40.0;
}
