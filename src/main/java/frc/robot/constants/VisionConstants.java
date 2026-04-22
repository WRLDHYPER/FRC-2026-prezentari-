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
  public static final double MAX_SINGLE_TAG_AMBIGUITY = 0.10; // was 0.15
  public static final double MAX_MULTI_TAG_AMBIGUITY = 0.25;
  // Maximum plausible position jump vs odometry at capture time (meters)
  public static final double MAX_PLAUSIBLE_JUMP_SINGLE = 0.4;
  public static final double MAX_PLAUSIBLE_JUMP_MULTI = 0.8;

  // Distance-scaled noise model (6328 Mechanical Advantage formula):
  //   xyStdDev = COEFFICIENT * (avgTagDistance² / tagCount)
  // This quadratically grows uncertainty with range, matching how pixel noise → position error
  // scales with distance. More tags reduce uncertainty proportionally.
  //
  // Multi-tag examples (COEFFICIENT = 0.005):
  //   3m / 4 tags → 0.011m   (close, very trusted)
  //   7m / 2 tags → 0.123m   (max detection range, appropriately skeptical)
  //  14.7m/ 2 tags → 0.540m  (observed field scenario, was incorrectly flat 0.3m)
  public static final double MULTI_TAG_XY_STD_DEV_COEFFICIENT = 0.04; // TODO: tune on real robot
  // Single-tag: higher coefficient — noisier and more ambiguous solve.
  public static final double SINGLE_TAG_XY_STD_DEV_COEFFICIENT = 0.15; // TODO: tune on real robot
  // Never trust vision for heading — Pigeon 2 gyro is far more accurate.
  public static final double VISION_THETA_STD_DEV = 9999.0;
  // Clamp avgTagDistance before applying formula to prevent absurd values.
  // Matches MAX_DETECTION_DISTANCE_METERS so real and sim behavior are consistent.
  public static final double MAX_TAG_DISTANCE_FOR_STD_DEV = 7.0; // meters

  // Simulation: FOV and max detection range.
  // LL3A spec: 68.8° H × 49.7° V. LL3 is slightly wider but close enough for sim.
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
