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
