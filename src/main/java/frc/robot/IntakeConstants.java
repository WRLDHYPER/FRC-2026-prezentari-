package frc.robot;

/** Tuning constants for the intake pivot and roller. CAN IDs are in {@link DeviceConstants}. */
public final class IntakeConstants {

  // Gear ratios
  // Motor -> intermediate shaft (CANcoder location): 37.5:1
  // Intermediate shaft -> pivot axle: 2:1 -> total 75:1 motor-to-axle
  public static final double ROTOR_TO_SENSOR_RATIO = 37.5;
  public static final double SENSOR_TO_MECHANISM_RATIO = 2.0;
  public static final double ROLLER_GEAR_RATIO = 0.5;

  // Setpoints in mechanism (pivot axle) rotations
  // 0.0 = deployed (arm fully extended, parallel to ground)
  // 0.16 = partial stow (arm raised for traversal under low obstacles)
  // 0.33 = fully stowed
  public static final double PIVOT_DEPLOYED_ROTATIONS = 0.0;
  public static final double PIVOT_PARTIAL_STOW_ROTATIONS = 0.16;
  public static final double PIVOT_STOWED_ROTATIONS = 0.33;
  public static final double PIVOT_AT_GOAL_TOLERANCE_ROTATIONS = 0.02;

  // CANcoder absolute offset - TODO: calibrate with Phoenix Tuner X
  public static final double CANCODER_OFFSET_ROTATIONS = 0.0; // TODO: calibrate

  // MotionMagic PID (Slot 0) — mockup estimates, tune on real robot
  public static final double PIVOT_KP = 120.0; // TODO: tune
  public static final double PIVOT_KI = 0.0;
  public static final double PIVOT_KD = 2.0; // TODO: tune
  public static final double PIVOT_KS = 0.25; // TODO: tune (static friction, V)
  public static final double PIVOT_KV = 0.13; // TODO: tune (V·s/rot)
  public static final double PIVOT_KA = 0.0; // TODO: tune (acceleration feedforward)
  // MotionMagic profile in mechanism (pivot axle) rot/s and rot/s²
  public static final double MOTION_MAGIC_CRUISE_VELOCITY = 2.0; // TODO: tune
  public static final double MOTION_MAGIC_ACCELERATION = 8.0; // TODO: tune

  // Voltage commands
  public static final double ROLLER_INTAKE_VOLTS = 6.0; // TODO: tune
  public static final double ROLLER_EJECT_VOLTS = -4.0; // TODO: tune

  // Current limits
  public static final double PIVOT_STATOR_CURRENT_LIMIT_AMPS = 40.0;
  public static final double ROLLER_STATOR_CURRENT_LIMIT_AMPS = 40.0;
}
