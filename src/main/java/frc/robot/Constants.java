package frc.robot;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.wpilibj.RobotBase;

/**
 * Runtime mode used by AdvantageKit. Always REAL on a roboRIO. Change simMode to switch between SIM
 * (physics sim) and REPLAY (log replay) when running on a desktop.
 */
public final class Constants {
  public static final Mode simMode = Mode.SIM;
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;
  public static final String RIO_BUS = "rio";
  public static final String CANIVORE_BUS = "ctre";

  public static final AprilTagFieldLayout FIELD_LAYOUT =
      AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);
  public static final double FIELD_LENGTH_METERS = FIELD_LAYOUT.getFieldLength();
  public static final double FIELD_WIDTH_METERS = FIELD_LAYOUT.getFieldWidth();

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
    public static final double MOTION_MAGIC_ACCELERATION = 0.0; // TODO: tune (rot/s^2)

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

  public static final class HoodConstants {
    // CAN ID - RoboRIO bus (shooter-side mechanism)
    public static final int MOTOR_ID = 0; // TODO: assign real ID

    // Gear ratios
    // Motor -> intermediate shaft: 1:2 (2:1 reduction)
    // Intermediate shaft (10T pinion) -> hood sector gear (163T): 16.3:1
    // Total motor -> hood: 32.6:1
    public static final double MOTOR_TO_SHAFT_RATIO = 2.0;
    public static final double SHAFT_PINION_TEETH = 10.0;
    public static final double HOOD_SECTOR_TEETH = 163.0;
    public static final double TOTAL_GEAR_RATIO =
        MOTOR_TO_SHAFT_RATIO * (HOOD_SECTOR_TEETH / SHAFT_PINION_TEETH); // 32.6

    // Angle limits in hood mechanism rotations - TODO: measure on real robot
    public static final double MIN_ANGLE_ROTATIONS = 0.0; // TODO: measure
    public static final double MAX_ANGLE_ROTATIONS = 0.0; // TODO: measure
    public static final double AT_GOAL_TOLERANCE_ROTATIONS = 0.005; // TODO: tune

    // MotionMagic PID (Slot 0) - TODO: tune on real robot
    public static final double KP = 0.0; // TODO: tune
    public static final double KI = 0.0;
    public static final double KD = 0.0; // TODO: tune
    public static final double KS = 0.0; // TODO: tune (static friction)
    public static final double KV = 0.0; // TODO: tune (velocity feedforward)
    public static final double KA = 0.0; // TODO: tune (acceleration feedforward)
    // MotionMagic profile in hood mechanism rotations
    public static final double MOTION_MAGIC_CRUISE_VELOCITY = 0.0; // TODO: tune (rot/s)
    public static final double MOTION_MAGIC_ACCELERATION = 0.0; // TODO: tune (rot/s^2)

    // Current limit
    public static final double STATOR_CURRENT_LIMIT_AMPS = 40.0;
  }

  public static final class ShooterConstants {
    // Left-side pair (two motors physically connected, then to drum)
    public static final int LEFT_LEADER_MOTOR_ID = 0; // TODO: assign real ID
    public static final int LEFT_FOLLOWER_MOTOR_ID = 0; // TODO: assign real ID
    // Right-side pair (two motors physically connected, then to drum; faces opposite direction)
    public static final int RIGHT_LEADER_MOTOR_ID = 0; // TODO: assign real ID
    public static final int RIGHT_FOLLOWER_MOTOR_ID = 0; // TODO: assign real ID

    public static final double SHOOT_VOLTS = 6.0; // TODO: tune per distance

    // Current limit
    public static final double CURRENT_LIMIT_AMPS = 60.0;
  }

  public static final class ShootConstants {
    // Target positions in blue-side WPILib origin coordinates (meters), TODO: measure on field
    public static final Translation2d HUB_BLUE = new Translation2d(0.0, 0.0); // TODO
    public static final Translation2d PASS_ZONE_1_BLUE = new Translation2d(0.0, 0.0); // TODO
    public static final Translation2d PASS_ZONE_2_BLUE = new Translation2d(0.0, 0.0); // TODO

    // Shoot zone bounds, blue-side rectangle (meters from blue wall), TODO: measure on field
    public static final double SHOOT_ZONE_X_MAX = 0.0; // TODO: max X from blue wall
    public static final double SHOOT_ZONE_Y_MIN = 0.0; // TODO
    public static final double SHOOT_ZONE_Y_MAX = 0.0; // TODO

    // Y threshold splitting Pass Zone 1 (below) from Pass Zone 2 (above)
    // Y does not flip in WPILib blue-origin convention, so same value for both alliances
    public static final double PASS_ZONE_Y_THRESHOLD = 4.0;

    // Heading PID constants (mirrors DriveCommands.joystickDriveAtAngle)
    public static final double HEADING_KP = 5.0;
    public static final double HEADING_KD = 0.4;
    public static final double HEADING_MAX_VEL_RAD_PER_S = 8.0;
    public static final double HEADING_MAX_ACCEL_RAD_PER_S2 = 20.0;

    // Rotational offset added to target heading, adjust if shooter does not face robot front
    public static final double SHOOTER_HEADING_OFFSET_RADIANS = 0.0;

    // LUT seed data: {distance_meters, value} pairs, TODO: tune with real shots
    public static final double[][] SHOOT_VOLTAGE_LUT_DATA = {
      {1.0, 4.0}, {2.0, 6.0}, {3.0, 8.0}, {4.0, 10.0}
    };
    public static final double[][] HOOD_ANGLE_LUT_DATA = {
      {1.0, 0.00}, {2.0, 0.05}, {3.0, 0.10}, {4.0, 0.15}
    };

    // Distance (m) -> shooter voltage (V)
    public static final InterpolatingDoubleTreeMap SHOOT_VOLTAGE_LUT =
        new InterpolatingDoubleTreeMap();
    // Distance (m) -> hood angle (mechanism rotations)
    public static final InterpolatingDoubleTreeMap HOOD_ANGLE_LUT =
        new InterpolatingDoubleTreeMap();

    static {
      for (double[] entry : SHOOT_VOLTAGE_LUT_DATA) {
        SHOOT_VOLTAGE_LUT.put(entry[0], entry[1]);
      }
      for (double[] entry : HOOD_ANGLE_LUT_DATA) {
        HOOD_ANGLE_LUT.put(entry[0], entry[1]);
      }
    }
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
