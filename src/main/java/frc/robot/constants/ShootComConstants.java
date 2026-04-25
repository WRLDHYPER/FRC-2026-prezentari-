package frc.robot.constants;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;

/**
 * Constants for the shoot command: target positions, LUTs, heading PID, and readiness thresholds.
 */
public final class ShootComConstants {

  // Target positions in blue-side WPILib origin coordinates (meters)
  // Hub center from maple-sim Arena2026Rebuilt source (RebuiltHub.blueHubPose)
  public static final Translation2d HUB_BLUE = new Translation2d(4.6, 4.05);
  // Pass zones: alliance-wall-side positions for throwing fuel when outside alliance zone
  public static final Translation2d PASS_ZONE_1_BLUE = new Translation2d(3.0, 2.0);
  public static final Translation2d PASS_ZONE_2_BLUE = new Translation2d(3.0, 6.0);

  // Shoot zone: blue alliance zone - robot aims at hub when X < 4.5 m (blue side)
  public static final double SHOOT_ZONE_X_MAX = 4.5;
  public static final double SHOOT_ZONE_Y_MIN = 0.0;
  public static final double SHOOT_ZONE_Y_MAX = 8;

  // Y threshold splitting Pass Zone 1 (below) from Pass Zone 2 (above)
  // Y does not flip in WPILib blue-origin convention, so same value for both alliances
  public static final double PASS_ZONE_Y_THRESHOLD = 4.03;

  // Heading PID constants (mirrors DriveCommands.joystickDriveAtAngle)
  public static final double HEADING_KP = 5.0;
  public static final double HEADING_KD = 0.4;
  public static final double HEADING_MAX_VEL_RAD_PER_S = 8.0;
  public static final double HEADING_MAX_ACCEL_RAD_PER_S2 = 20.0;

  // Shooter faces the BACK of the robot (π rad offset so back faces the hub)
  public static final double SHOOTER_HEADING_OFFSET_RADIANS = Math.PI;

  // Readiness thresholds — feeder/rollerFloor only run when both conditions are met
  /** Heading error threshold (radians) before feeding starts (~3°). */
  public static final double HEADING_TOLERANCE_RADIANS = 0.05;
  /** Allowed shooter velocity error (RPS) relative to setpoint before feeding starts (~5%). */
  public static final double SHOOTER_READY_RPS_TOLERANCE = 3.0;
  /** Shooter voltage applied after command ends, keeping flywheel warm for the next shot. */
  public static final double SHOOTER_IDLE_VOLTS = 2.0;

  // LUT seed data: {distance_meters, rps} pairs
  public static final double[][] SHOOT_VELOCITY_LUT_DATA = {
    {1, 25.0},
    {1.5, 26.0},
    {2.0, 27.0},
    {2.5, 29.0},
    {3.0, 31.4},
    {3.5, 31.4},
    {4.0, 34.4},
    {4.5, 34.6},
    {5.0, 36.5},
    {6.0, 39.0}
  };

  // LUT seed data: {distance_meters, mechansim rotations} pairs
  public static final double[][] HOOD_ANGLE_LUT_DATA = {
    {1, 0},
    {1.5, 0.25},
    {2, 0.37},
    {2.5, 0.42},
    {3.0, 0.52},
    {3.5, 0.56},
    {4.0, 0.6},
    {4.5, 0.66},
    {5.0, 0.72},
    {6.0, 0.82}
  };

  // Distance (m) -> shooter velocity (RPS)
  public static final InterpolatingDoubleTreeMap SHOOT_VELOCITY_LUT =
      new InterpolatingDoubleTreeMap();
  // Distance (m) -> hood angle (mechanism rotations)
  public static final InterpolatingDoubleTreeMap HOOD_ANGLE_LUT = new InterpolatingDoubleTreeMap();

  static {
    for (double[] entry : SHOOT_VELOCITY_LUT_DATA) {
      SHOOT_VELOCITY_LUT.put(entry[0], entry[1]);
    }
    for (double[] entry : HOOD_ANGLE_LUT_DATA) {
      HOOD_ANGLE_LUT.put(entry[0], entry[1]);
    }
  }
}
