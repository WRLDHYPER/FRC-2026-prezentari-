package frc.robot.subsystems.vision;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.constants.VisionConstants;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import java.util.function.Supplier;

/**
 * Vision IO simulation implementation. Uses the robot's true pose from maple-sim and raycasts
 * against the WPILib AprilTag field layout to produce realistic vision measurements with noise.
 *
 * <p>NOTE: WPILib 2026 ships with the 2025 Reefscape layout as {@code kDefaultField}. Update to the
 * 2026 field layout once it is available in WPILib.
 */
public class VisionIOSim implements VisionIO {
  // Loaded once for all instances; null if loading fails (disables sim vision gracefully)
  private static final AprilTagFieldLayout FIELD_LAYOUT;

  static {
    AprilTagFieldLayout layout = null;
    try {
      layout = AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);
    } catch (Exception e) {
      System.err.println("[VisionIOSim] Failed to load AprilTag field layout: " + e.getMessage());
    }
    FIELD_LAYOUT = layout;
  }

  // XY noise sigma per meter of average tag distance (meters/meter)
  private static final double XY_NOISE_M_PER_M = 0.02;
  // Heading noise sigma (degrees)
  private static final double HEADING_NOISE_DEG = 0.5;
  // Simulated camera latency (seconds)
  private static final double LATENCY_SECONDS = 0.05;

  private final Supplier<Pose2d> robotPoseSupplier;
  private final Transform3d robotToCamera;
  private final double hFovRadians;
  private final double vFovRadians;
  private final Random random = new Random();

  /**
   * @param robotPoseSupplier Supplier of the robot's true 2D pose (from maple-sim
   *     SwerveDriveSimulation).
   * @param robotToCamera Transform from robot center to camera (position + facing direction in
   *     robot frame).
   */
  public VisionIOSim(Supplier<Pose2d> robotPoseSupplier, Transform3d robotToCamera) {
    this.robotPoseSupplier = robotPoseSupplier;
    this.robotToCamera = robotToCamera;
    this.hFovRadians = Math.toRadians(VisionConstants.CAMERA_FOV_DEGREES);
    this.vFovRadians = Math.toRadians(VisionConstants.CAMERA_VFOV_DEGREES);
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    if (FIELD_LAYOUT == null) return;

    // Compute camera pose in field frame from ground-truth robot pose
    Pose3d robotPose = new Pose3d(robotPoseSupplier.get());
    Pose3d cameraPose = robotPose.transformBy(robotToCamera);

    // Find all AprilTags visible from this camera
    List<AprilTag> visible = new ArrayList<>();
    for (AprilTag tag : FIELD_LAYOUT.getTags()) {
      Pose3d tagPose = tag.pose;

      // Distance check
      double distance = cameraPose.getTranslation().getDistance(tagPose.getTranslation());
      if (distance > VisionConstants.MAX_DETECTION_DISTANCE_METERS) continue;

      // Tag facing check: the tag's local +X axis is its outward normal. If that normal has a
      // negative dot product with the tag-to-camera vector, the tag is facing away.
      Translation3d tagNormal = new Translation3d(1, 0, 0).rotateBy(tagPose.getRotation());
      Translation3d tagToCamera = cameraPose.getTranslation().minus(tagPose.getTranslation());
      double facingDot =
          tagNormal.getX() * tagToCamera.getX()
              + tagNormal.getY() * tagToCamera.getY()
              + tagNormal.getZ() * tagToCamera.getZ();
      if (facingDot <= 0.0) continue; // tag face is pointing away from camera

      // FOV check: express tag in camera frame (+X = forward, +Y = left, +Z = up).
      Pose3d tagInCamera = tagPose.relativeTo(cameraPose);
      if (tagInCamera.getX() <= 0.0) continue; // behind camera

      double horizontalAngle = Math.atan2(Math.abs(tagInCamera.getY()), tagInCamera.getX());
      if (horizontalAngle > hFovRadians / 2.0) continue;

      double verticalAngle = Math.atan2(Math.abs(tagInCamera.getZ()), tagInCamera.getX());
      if (verticalAngle > vFovRadians / 2.0) continue;

      visible.add(tag);
    }

    if (visible.isEmpty()) {
      inputs.hasTarget = false;
      inputs.tagCount = 0;
      inputs.avgTagDistance = 0.0;
      inputs.visibleTagPoses = new Pose3d[0];
      return;
    }

    // Reconstruct robot pose from camera pose (inverse of the forward transform)
    Pose3d estimatedRobotPose = cameraPose.transformBy(robotToCamera.inverse());

    // Scale noise by average tag distance — use a plain loop to avoid Stream allocation.
    double totalDist = 0.0;
    for (int j = 0; j < visible.size(); j++) {
      totalDist += cameraPose.getTranslation().getDistance(visible.get(j).pose.getTranslation());
    }
    double avgDist = totalDist / visible.size();
    double xySigma = XY_NOISE_M_PER_M * avgDist;

    Pose3d[] visiblePoses = new Pose3d[visible.size()];
    for (int j = 0; j < visible.size(); j++) {
      visiblePoses[j] = visible.get(j).pose;
    }

    inputs.connected = true;
    inputs.hasTarget = true;
    inputs.visibleTagPoses = visiblePoses;
    inputs.poseX = estimatedRobotPose.getX() + random.nextGaussian() * xySigma;
    inputs.poseY = estimatedRobotPose.getY() + random.nextGaussian() * xySigma;
    inputs.poseYawDegrees =
        estimatedRobotPose.getRotation().toRotation2d().getDegrees()
            + random.nextGaussian() * HEADING_NOISE_DEG;
    inputs.tagCount = visible.size();
    inputs.avgTagDistance = avgDist;
    inputs.tagAmbiguity = 0.0; // unambiguous in sim
    inputs.worstTagAmbiguity = 0.0;
    inputs.latencySeconds = LATENCY_SECONDS;
    inputs.captureTimestamp = Timer.getFPGATimestamp() - LATENCY_SECONDS;
  }
}
