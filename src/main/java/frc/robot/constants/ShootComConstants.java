package frc.robot.constants;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;

/**
 * Constants for the shoot command: target positions, LUTs, heading PID, and readiness thresholds.
 */
public final class ShootComConstants {

  // Target positions in blue-side WPILib origin coordinates (meters)
  // Hub center from maple-sim Arena2026Rebuilt source (RebuiltHub.blueHubPose)
  public static final Translation2d HUB_BLUE = new Translation2d(4.5974, 4.0345);
  // Pass zones: alliance-wall-side positions for throwing fuel when outside alliance zone
  public static final Translation2d PASS_ZONE_1_BLUE = new Translation2d(2.6, 1.6);
  public static final Translation2d PASS_ZONE_2_BLUE =
      new Translation2d(2.6, Constants.FIELD_WIDTH_METERS - 1.6);

  // Shoot zone: blue alliance zone — robot aims at hub when X < 4.5 m (blue side)
  public static final double SHOOT_ZONE_X_MAX = 4.5;
  public static final double SHOOT_ZONE_Y_MIN = 0.5; // TODO: refine
  public static final double SHOOT_ZONE_Y_MAX = 7.5; // TODO: refine

  // Y threshold splitting Pass Zone 1 (below) from Pass Zone 2 (above)
  // Y does not flip in WPILib blue-origin convention, so same value for both alliances
  public static final double PASS_ZONE_Y_THRESHOLD = 4.0;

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
  /** Minimum shooter velocity (RPS) before feeding starts. */
  public static final double SHOOTER_READY_MIN_RPS = 15.0;
  /** Shooter voltage applied after command ends, keeping flywheel warm for the next shot. */
  public static final double SHOOTER_IDLE_VOLTS = 3.0;

  // LUT seed data: {distance_meters, value} pairs — derived from sim physics
  // Hub center Z = 1.5748 m; launch Z = 0.52 m; rise target = 1.0548 m; g_sim = 11 m/s²
  // Launch angle 55°; drum radius 0.0508 m; shooter -0.25 m behind robot center (0.25 m closer)
  // Exit speed v = sqrt(11·d²/(2·cos²(55°)·(d·tan(55°)−1.0548))) where d = robot_dist − 0.25
  // Voltage = v / (2π×0.0508 × 97/12) ≈ v / 2.58  (Kraken X60 FOC, free speed 97 RPS at 12 V)
  // Tune these values on the real robot — sim-matched but not hardware-calibrated
  public static final double[][] SHOOT_VOLTAGE_LUT_DATA = {
    {1.5, 2.3}, {2.5, 2.4}, {3.5, 2.7}, {4.5, 3.0}, {6.0, 3.4}
  };
  // Hood angle in mechanism rotations: higher = steeper trajectory
  // Close range needs steep angle to reach hub height; long range needs more pitch for gravity
  // TODO: tune — values are proportionally scaled from old 32.6:1 mechanism to new 3:1
  public static final double[][] HOOD_ANGLE_LUT_DATA = {
    {1.5, 0.93}, {2.5, 0.84}, {3.5, 0.84}, {4.5, 1.03}, {6.0, 1.31}
  };

  // Distance (m) -> shooter voltage (V)
  public static final InterpolatingDoubleTreeMap SHOOT_VOLTAGE_LUT =
      new InterpolatingDoubleTreeMap();
  // Distance (m) -> hood angle (mechanism rotations)
  public static final InterpolatingDoubleTreeMap HOOD_ANGLE_LUT = new InterpolatingDoubleTreeMap();

  static {
    for (double[] entry : SHOOT_VOLTAGE_LUT_DATA) {
      SHOOT_VOLTAGE_LUT.put(entry[0], entry[1]);
    }
    for (double[] entry : HOOD_ANGLE_LUT_DATA) {
      HOOD_ANGLE_LUT.put(entry[0], entry[1]);
    }
  }
}
