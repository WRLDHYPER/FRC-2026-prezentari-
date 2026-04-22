package frc.robot.constants;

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

  // CANcoder absolute offset
  public static final double CANCODER_OFFSET_ROTATIONS = -0.08056640625;

  // MotionMagic PID (Slot 0) — tuned from Tuner X CSV, 2026-04-22
  public static final double PIVOT_KP = 90.0;
  public static final double PIVOT_KI = 0.0;
  public static final double PIVOT_KD = 3.0;
  public static final double PIVOT_KS = 0.32; // static friction (V)
  public static final double PIVOT_KV = 0.13; // V·s/rot
  public static final double PIVOT_KA = 0.0; // TODO: tune (acceleration feedforward)
  // kG: gravity feedforward with Arm_Cosine profile. Assumes position 0.0 = arm horizontal.
  // If deployed (0.0 rot) is not horizontal, this will need adjustment.
  public static final double PIVOT_KG = 0.45; // TODO: verify arm geometry at pos=0
  // MotionMagic profile in mechanism (pivot axle) rot/s and rot/s²
  public static final double MOTION_MAGIC_CRUISE_VELOCITY = 1.75;
  public static final double MOTION_MAGIC_ACCELERATION = 8.0;

  // Slow retract rate used during shooting to avoid jamming fuel (mechanism rotations per second)
  public static final double SLOW_PARTIAL_STOW_RATE_ROT_PER_S = 0.35;

  // Voltage commands
  public static final double ROLLER_INTAKE_VOLTS = 12.0;
  public static final double ROLLER_EJECT_VOLTS = -4.0;

  // Current limits
  public static final double PIVOT_STATOR_CURRENT_LIMIT_AMPS = 40.0;
  public static final double ROLLER_STATOR_CURRENT_LIMIT_AMPS = 40.0;
}
