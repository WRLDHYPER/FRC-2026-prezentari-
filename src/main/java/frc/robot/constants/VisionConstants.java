package frc.robot.constants;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;

/** Constants for vision pose estimation: camera mounts, Limelight names, and filter thresholds. */
public final class VisionConstants {

  // Limelight hostnames as configured on each unit's web interface
  public static final String[] LIMELIGHT_NAMES = {
    "limelight-left", "limelight-right", "limelight-front", "limelight-back"
  };

  // Pose estimation filter thresholds
  public static final int MIN_TAG_COUNT = 1;
  public static final double MAX_POSE_DISTANCE_METERS = 5.0;
  // Reject vision measurements when rotating faster than this (rad/s) — MegaTag2 is yaw-rate
  // sensitive.
  public static final double MAX_VISION_OMEGA_RAD_PER_SEC = 2.0;
  // Reject vision measurements when moving faster than this (m/s) — reduces motion-blur / latency
  // errors.
  public static final double MAX_VISION_SPEED_MPS = 3.5;
  // Per-tag-count distance limits (meters)
  public static final double MAX_SINGLE_TAG_DISTANCE_M = 4.0;
  public static final double MAX_MULTI_TAG_DISTANCE_M = 6.0;
  // Per-tag-count ambiguity limits
  // Tighter single-tag ambiguity threshold — single-tag solves are more sensitive to bad geometry.
  public static final double MAX_SINGLE_TAG_AMBIGUITY = 0.10;
  public static final double MAX_MULTI_TAG_AMBIGUITY = 0.25;
  // Maximum plausible position jump vs odometry at capture time (meters).
  // Tight — bad measurements are kept out of the Kalman. Stale-state reseeds handle large drifts
  // after STALE_SEED_TIMEOUT_SECONDS (hard setPose), so we don't need looser thresholds here.
  public static final double MAX_PLAUSIBLE_JUMP_SINGLE = 0.4;
  public static final double MAX_PLAUSIBLE_JUMP_MULTI = 0.8;
  // Seconds without an accepted measurement before the next high-quality multi-tag estimate
  // triggers a hard setPose() reseed instead of a Kalman addVisionMeasurement().
  public static final double STALE_SEED_TIMEOUT_SECONDS = 3.5;
  // Minimum score threshold for force-reseeding (initial seed or stale reseed).
  // score = tagCount*2 - avgTagDist*0.4 - worstAmbiguity*3. Requires at least 2 tags.
  public static final double MIN_RESEED_SCORE = 1.5;
  // Distance-scaled noise model:
  //   xyStdDev = COEFFICIENT * avgTagDistance²  (multi-tag divides by tagCount)
  // Multi-tag examples (COEFFICIENT = 0.005):
  //   3m / 4 tags → 0.011m   (close, nearly fully trusted)
  //   4m / 2 tags → 0.040m   (typical, highly trusted)
  //   7m / 2 tags → 0.123m   (max range, moderately trusted)
  public static final double MULTI_TAG_XY_STD_DEV_COEFFICIENT = 0.005;
  // Single-tag: higher coefficient — noisier and more ambiguous solve.
  public static final double SINGLE_TAG_XY_STD_DEV_COEFFICIENT = 0.02;
  // Heading trust: multi-tag uses distance-based formula; single-tag fully distrusts vision yaw.
  // Pigeon 2 gyro is far more accurate for heading; vision yaw is only a mild correction at range.
  public static final double MULTI_TAG_ROT_STD_DEV_COEFFICIENT = 0.01;
  public static final double VISION_THETA_STD_DEV = 9999.0; // single-tag: reject heading
  // Clamp avgTagDistance before applying formula to prevent absurd values.
  // Matches MAX_DETECTION_DISTANCE_METERS so real and sim behavior are consistent.
  public static final double MAX_TAG_DISTANCE_FOR_STD_DEV = 7.0; // meters

  // Index of the back-facing camera in the ios/inputs arrays.
  // During shooting the back limelight faces the hub and is evaluated with the yaw-rate
  // filter bypassed so it can reseed even while the heading PID is still converging.
  public static final int BACK_CAMERA_INDEX = 3;

  // Simulation: FOV and max detection range.
  // LL3A spec: 68.8 H × 49.7 V. LL3 is slightly wider but close enough for sim.
  public static final double CAMERA_FOV_DEGREES = 68.8;
  public static final double CAMERA_VFOV_DEGREES = 49.7;
  public static final double MAX_DETECTION_DISTANCE_METERS = 7.0;

  // Robot-to-camera transforms: camera position/orientation relative to robot center.
  // Coordinate frame: WPILib robot frame (X forward, Y left, Z up).
  // Rotation3d(roll, pitch, yaw) — identity = camera facing robot +X.
  // Positions sourced from AdvantageScope robot config (Robot_Delta/config.json).
  public static final Transform3d ROBOT_TO_LIMELIGHT_LEFT =
      new Transform3d(
          new Translation3d(-0.209, 0.328, 0.416),
          new Rotation3d(Math.PI, 0.0, Math.PI / 2.0)); // faces +Y (left), inverted mount

  public static final Transform3d ROBOT_TO_LIMELIGHT_RIGHT =
      new Transform3d(
          new Translation3d(-0.209, -0.328, 0.416),
          new Rotation3d(0.0, 0.0, -Math.PI / 2.0)); // faces -Y (right)

  public static final Transform3d ROBOT_TO_LIMELIGHT_BACK =
      new Transform3d(
          new Translation3d(-0.336, 0.0, 0.417),
          new Rotation3d(0.0, 0.0, Math.PI)); // faces -X (back)

  public static final Transform3d ROBOT_TO_LIMELIGHT_FRONT =
      new Transform3d(
          new Translation3d(0.617, 0.0, 0.263),
          new Rotation3d(0.0, Math.toRadians(-15.0), 0.0)); // faces +X (fwd), pitched down 15°
}
