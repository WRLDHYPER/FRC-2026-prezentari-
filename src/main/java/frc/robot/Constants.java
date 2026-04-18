package frc.robot;

import edu.wpi.first.wpilibj.RobotBase;

/**
 * This class defines the runtime mode used by AdvantageKit. The mode is always "real" when running
 * on a roboRIO. Change the value of "simMode" to switch between "sim" (physics sim) and "replay"
 * (log replay from a file).
 */
public final class Constants {
  public static final Mode simMode = Mode.SIM;
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;
  public static final String RIO_BUS = "rio";
  public static final String CANIVORE_BUS = "ctre";

  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }

  public static final class IntakeConstants {
    public static final int PIVOT_MOTOR_ID = 0; // TODO: assign real ID
    public static final int ROLLER_MOTOR_ID = 0; // TODO: assign real ID
    public static final int PIVOT_CANCODER_ID = 0; // TODO: assign real ID

    // Gear ratios
    // Motor -> intermediate shaft (CANcoder location): 37.5:1
    // Intermediate shaft -> pivot axle: 2:1 -> total 75:1 motor-to-axle
    public static final double ROTOR_TO_SENSOR_RATIO = 37.5;
    public static final double SENSOR_TO_MECHANISM_RATIO = 2.0;
    public static final double ROLLER_GEAR_RATIO = 0.5;

    // Setpoints in mechanism (pivot axle) rotations - TODO: measure on real robot
    public static final double PIVOT_STOWED_ROTATIONS = 0.0; // TODO: measure
    public static final double PIVOT_DEPLOYED_ROTATIONS = 0.0; // TODO: measure
    public static final double PIVOT_AT_GOAL_TOLERANCE_ROTATIONS = 0.02;

    // CANcoder absolute offset - TODO: calibrate with Phoenix Tuner X
    public static final double CANCODER_OFFSET_ROTATIONS = 0.0; // TODO: calibrate

    // MotionMagic PID (Slot 0) - TODO: tune on real robot
    public static final double PIVOT_KP = 0.0; // TODO: tune
    public static final double PIVOT_KI = 0.0;
    public static final double PIVOT_KD = 0.0; // TODO: tune
    public static final double PIVOT_KS = 0.0; // TODO: tune (static friction)
    public static final double PIVOT_KV = 0.0; // TODO: tune (velocity feedforward)
    public static final double PIVOT_KA = 0.0; // TODO: tune (acceleration feedforward)
    // MotionMagic profile in mechanism (pivot axle) units
    public static final double MOTION_MAGIC_CRUISE_VELOCITY = 0.0; // TODO: tune (rot/s)
    public static final double MOTION_MAGIC_ACCELERATION = 0.0; // TODO: tune (rot/s²)

    // Voltage commands
    public static final double ROLLER_INTAKE_VOLTS = 6.0; // TODO: tune
    public static final double ROLLER_EJECT_VOLTS = -4.0; // TODO: tune

    // Current limits
    public static final double PIVOT_STATOR_CURRENT_LIMIT_AMPS = 40.0;
    public static final double ROLLER_STATOR_CURRENT_LIMIT_AMPS = 40.0;
  }

  public static final class RollerFloorConstants {
    // CAN ID - CANivore bus "ctre"
    public static final int MOTOR_ID = 0; // TODO: assign real ID

    // Gear ratio: 1:3 (3 motor rotations per 1 output rotation)
    public static final double GEAR_RATIO = 3.0;

    // Voltage commands
    public static final double FORWARD_VOLTS = 6.0; // TODO: tune
    public static final double REVERSE_VOLTS = -6.0; // TODO: tune

    // Current limit
    public static final double STATOR_CURRENT_LIMIT_AMPS = 60.0;
  }

  public static final class FeederConstants {
    public static final int LEAD_MOTOR_ID = 0; // TODO: assign real ID
    public static final int FOLLOWER_MOTOR_ID = 0; // TODO: assign real ID

    // Gear ratio: 1:3 final drive (3 motor rotations per 1 output rotation)
    public static final double GEAR_RATIO = 3.0;

    // Voltage commands
    public static final double FORWARD_VOLTS = 8.0; // TODO: tune
    public static final double REVERSE_VOLTS = -4.0; // TODO: tune

    // Current limit
    public static final double STATOR_CURRENT_LIMIT_AMPS = 40.0;
  }

  public static final class ShooterConstants {
    public static final int TOP_LEFT_MOTOR_ID = 0; // TODO: assign real ID
    public static final int TOP_RIGHT_MOTOR_ID = 0; // TODO: assign real ID
    public static final int BOTTOM_LEFT_MOTOR_ID = 0; // TODO: assign real ID
    public static final int BOTTOM_RIGHT_MOTOR_ID = 0; // TODO: assign real ID

    public static final double SHOOT_TOP_VOLTS = 6.0; // TODO: tune per distance
    public static final double SHOOT_BOTTOM_VOLTS = 6.0; // TODO: tune per distance

    // Current limit
    public static final double CURRENT_LIMIT_AMPS = 60.0;
  }

  public static final class VisionConstants {
    // Limelight hostnames as configured on each unit's web interface
    public static final String[] LIMELIGHT_NAMES = {
      "limelight-left", "limelight-right", "limelight-front", "limelight-back"
    };

    // Pose estimation filter thresholds
    public static final double MAX_AMBIGUITY = 0.3;
    public static final int MIN_TAG_COUNT = 1;
    public static final double MAX_POSE_DISTANCE_METERS = 5.0;

    // Standard deviations [x_m, y_m, theta_rad] passed to pose estimator
    // Single-tag: trust XY less, don't trust heading at all
    public static final double SINGLE_TAG_XY_STD_DEV = 0.9; // TODO: tune
    public static final double SINGLE_TAG_THETA_STD_DEV = 9999.0; // ignore heading
    // Multi-tag: trust more
    public static final double MULTI_TAG_XY_STD_DEV = 0.3; // TODO: tune
    public static final double MULTI_TAG_THETA_STD_DEV = 0.5; // TODO: tune
  }
}
