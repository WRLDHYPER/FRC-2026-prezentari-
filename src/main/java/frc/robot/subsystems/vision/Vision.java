package frc.robot.subsystems.vision;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.constants.Constants;
import frc.robot.constants.VisionConstants;
import frc.robot.subsystems.drive.Drive;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;

/**
 * Reads AprilTag pose estimates from the Limelight cameras and sends accepted measurements to the
 * drive subsystem to improve odometry accuracy.
 *
 * <p>Each loop the best camera reading that passes all the filters gets submitted to the pose
 * estimator. The pose is only hard-reset on the first valid reading or after vision has been lost
 * for a while, and only when we have a solid multi-tag measurement.
 */
public class Vision extends SubsystemBase {

  private final Drive drive;
  private final VisionIO[] ios;
  private final VisionIOInputsAutoLogged[] inputs;
  // Robot-to-camera transforms used for drawing rays in AdvantageScope.
  private final Transform3d[] robotToCameras;
  // Returns true while a ShootCommand is running.
  private final BooleanSupplier isShooting;

  // Odometry seeding state
  private boolean hasSeededFromVision = false;
  private double lastVisionUpdateTimestamp = 0.0;

  /**
   * Marks vision as already seeded, for example when PathPlanner resets the pose at auto start.
   * This lets vision start contributing corrections right away.
   */
  public void markSeeded() {
    hasSeededFromVision = true;
    lastVisionUpdateTimestamp = Timer.getFPGATimestamp();
  }

  /**
   * @param drive The drive subsystem that receives the vision measurements.
   * @param isShooting Returns true while shooting. The back camera gets a relaxed rotation filter
   *     while shooting so it can still contribute while the heading PID is turning.
   * @param robotToCameras Robot-to-camera transforms for drawing rays. Pass empty array to skip.
   * @param ios One VisionIO per camera, in order: left, right, back.
   */
  public Vision(
      Drive drive, BooleanSupplier isShooting, Transform3d[] robotToCameras, VisionIO... ios) {
    this.drive = drive;
    this.isShooting = isShooting;
    this.ios = ios;
    this.robotToCameras = robotToCameras;
    this.inputs = new VisionIOInputsAutoLogged[ios.length];
    for (int i = 0; i < ios.length; i++) {
      inputs[i] = new VisionIOInputsAutoLogged();
    }
  }

  /** Overload without isShooting. The back camera reseed during shooting is disabled. */
  public Vision(Drive drive, Transform3d[] robotToCameras, VisionIO... ios) {
    this(drive, () -> false, robotToCameras, ios);
  }

  /** Convenience overload that skips ray logging (used for REPLAY stubs). */
  public Vision(Drive drive, VisionIO... ios) {
    this(drive, () -> false, new Transform3d[0], ios);
  }

  @Override
  public void periodic() {
    double headingDeg = drive.getRotation().getDegrees();

    // Get robot speed once and reuse it for all camera checks this cycle.
    ChassisSpeeds speeds = drive.getChassisSpeeds();
    double robotSpeed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
    double omega = speeds.omegaRadiansPerSecond;
    Pose2d currentPose = drive.getPose();

    double now = Timer.getFPGATimestamp();
    double yawRateDegPerSec = Math.toDegrees(omega);
    double pitchDeg = drive.getGyroPitchDegrees();
    double rollDeg = drive.getGyroRollDegrees();
    int candidateCount = 0;
    VisionCandidate bestCandidate = null;

    for (int i = 0; i < ios.length; i++) {
      // Send robot orientation to the Limelight before reading pose. MegaTag2 needs this.
      // Including pitch and roll helps it correct for tilting on ramps or bumps.
      ios[i].setRobotOrientation(headingDeg, yawRateDegPerSec, pitchDeg, rollDeg);

      ios[i].updateInputs(inputs[i]);
      String cameraName =
          i < VisionConstants.LIMELIGHT_NAMES.length
              ? VisionConstants.LIMELIGHT_NAMES[i]
              : "Camera" + i;
      Logger.processInputs("Vision/" + cameraName, inputs[i]);
      logTagRays(i, cameraName);

      VisionCandidate candidate = evaluateCamera(i, omega, robotSpeed, currentPose, now);
      if (candidate != null) {
        candidateCount++;
        if (bestCandidate == null || candidate.score > bestCandidate.score) {
          bestCandidate = candidate;
        }
      }
    }

    // While shooting, re-check the back camera without the rotation speed filter.
    // The back camera faces the hub so it usually sees tags clearly, but the heading PID
    // causes us to be spinning so the normal filter would block it.
    // All other checks still apply.
    boolean shootReseedApplied = false;
    if (isShooting.getAsBoolean() && VisionConstants.BACK_CAMERA_INDEX < ios.length) {
      VisionCandidate shootCandidate =
          evaluateCamera(VisionConstants.BACK_CAMERA_INDEX, 0.0, robotSpeed, currentPose, now);
      if (shootCandidate != null) {
        // Back camera during shooting is usually the best source, so use it.
        bestCandidate = shootCandidate;
        shootReseedApplied = true;
      }
    }
    Logger.recordOutput("Vision/ShootReseedApplied", shootReseedApplied);

    if (bestCandidate != null) {
      boolean isStale =
          (now - lastVisionUpdateTimestamp) > VisionConstants.STALE_SEED_TIMEOUT_SECONDS;
      boolean poseInsideField = isPoseInsideField(currentPose);
      // Only hard-reset the pose when we have a solid multi-tag reading.
      // This prevents a bad single-tag reading from jumping the pose to the wrong place.
      // When already outside the field, drop the score requirement — any multi-tag reading is
      // better than staying in an impossible state.
      boolean highQuality =
          bestCandidate.tagCount >= 2
              && (poseInsideField ? bestCandidate.score >= VisionConstants.MIN_RESEED_SCORE : true);
      // Also force a hard-reset when the odometry pose is outside the field — the estimator
      // has gone to an impossible state and needs an immediate hard correction.
      boolean forceReseed = (!hasSeededFromVision || isStale || !poseInsideField) && highQuality;

      double distFromOdometry =
          bestCandidate.pose.getTranslation().getDistance(currentPose.getTranslation());
      Logger.recordOutput("Vision/BestCandidateDistFromOdometry", distFromOdometry);
      Logger.recordOutput("Vision/ForcedReseed", forceReseed);
      Logger.recordOutput("Vision/OdometryPoseInsideField", poseInsideField);
      Logger.recordOutput("Vision/CandidateCount", candidateCount);
      Logger.recordOutput("Vision/BestScore", bestCandidate.score);

      if (forceReseed) {
        // Hard-reset the pose to the best camera reading.
        drive.setPose(bestCandidate.pose);
        hasSeededFromVision = true;
        lastVisionUpdateTimestamp = now;
      } else if (hasSeededFromVision) {
        // Submit only the best camera reading to avoid conflicting updates.
        drive.addVisionMeasurement(
            bestCandidate.pose, bestCandidate.timestamp, bestCandidate.stdDevs);
        lastVisionUpdateTimestamp = now;
      }
      // If we don't have a good reading yet, skip to avoid corrupting an uninitialized pose.
    }

    // Log and alert whenever the estimated pose goes outside the field — useful for diagnosing
    // odometry divergence in post-match log review and real-time DS console.
    boolean odomHealthy = isPoseInsideField(currentPose);
    Logger.recordOutput("Vision/OdometryHealthy", odomHealthy);
    if (!odomHealthy) {
      DriverStation.reportWarning(
          String.format(
              "[Vision] Odometry outside field: (%.2f, %.2f)",
              currentPose.getX(), currentPose.getY()),
          false);
    }
  }

  /**
   * Checks one camera against all the filters. Returns a VisionCandidate if it passes, or null if
   * the reading should be ignored.
   */
  private VisionCandidate evaluateCamera(
      int i, double omega, double robotSpeed, Pose2d currentPose, double now) {

    VisionIOInputsAutoLogged in = inputs[i];

    if (!in.hasTarget || in.tagCount == 0) return null;

    Pose2d pose = new Pose2d(in.poseX, in.poseY, Rotation2d.fromDegrees(in.poseYawDegrees));

    // Reject poses outside field bounds
    if (!isPoseInsideField(pose)) return null;

    // Reject if the 3D height solve is wildly wrong — the robot is on the ground so |Z| should
    // be well under 0.5 m even at the top of a bump (~16.5 cm). A large Z signals corrupted data.
    if (Math.abs(in.poseZ) > VisionConstants.MAX_POSE_Z_METERS) return null;

    // When odometry is already outside the field, accept any multi-tag reading regardless of
    // rotation or speed — recovering to a valid pose outweighs accuracy concerns.
    boolean criticalRecovery = !isPoseInsideField(currentPose) && in.tagCount >= 2;

    // Skip if rotating too fast since MegaTag2 accuracy drops with yaw rate
    if (!criticalRecovery && Math.abs(omega) > VisionConstants.MAX_VISION_OMEGA_RAD_PER_SEC)
      return null;

    // Skip if moving too fast to reduce errors from camera blur and timing lag
    if (!criticalRecovery && robotSpeed > VisionConstants.MAX_VISION_SPEED_MPS) return null;

    // Per-tag-count distance limits
    if (in.tagCount < 2 && in.avgTagDistance > VisionConstants.MAX_SINGLE_TAG_DISTANCE_M)
      return null;
    if (in.tagCount >= 2 && in.avgTagDistance > VisionConstants.MAX_MULTI_TAG_DISTANCE_M)
      return null;

    // Check ambiguity using the worst tag, not the average
    if (in.tagCount < 2 && in.worstTagAmbiguity > VisionConstants.MAX_SINGLE_TAG_AMBIGUITY)
      return null;
    if (in.tagCount >= 2 && in.worstTagAmbiguity > VisionConstants.MAX_MULTI_TAG_AMBIGUITY)
      return null;

    // Reject the pose if it is too far from our odometry position at the time the image was taken.
    // Skip this check entirely when odometry is already outside the field — the pose is clearly
    // wrong and the plausibility limit would only block us from recovering.
    if (hasSeededFromVision) {
      boolean isStale =
          (now - lastVisionUpdateTimestamp) > VisionConstants.STALE_SEED_TIMEOUT_SECONDS;
      boolean odometryPoseValid = isPoseInsideField(currentPose);

      if (odometryPoseValid) {
        Pose2d poseAtCapture = drive.samplePoseAt(in.captureTimestamp).orElse(currentPose);
        double distFromCapture = pose.getTranslation().getDistance(poseAtCapture.getTranslation());

        double speedBuffer = robotSpeed * 0.05;
        double maxJump =
            (in.tagCount >= 2
                    ? VisionConstants.MAX_PLAUSIBLE_JUMP_MULTI
                    : VisionConstants.MAX_PLAUSIBLE_JUMP_SINGLE)
                + speedBuffer;

        if (!isStale && distFromCapture > maxJump) return null;
        // If vision has been lost, still limit single-tag jumps to 2 meters
        if (isStale && in.tagCount < 2 && distFromCapture > 2.0) return null;
      } else {
        // Odometry is outside the field — skip plausibility check for multi-tag.
        // Single-tag is still too noisy to trust for a large correction; reject it.
        if (in.tagCount < 2) return null;
      }
    }

    // Set trust values based on tag distance (farther tags are less trustworthy)
    double clampedDist = Math.min(in.avgTagDistance, VisionConstants.MAX_TAG_DISTANCE_FOR_STD_DEV);
    double d2 = clampedDist * clampedDist;
    double xyStdDev;
    double rotStdDev;
    if (in.tagCount >= 2) {
      xyStdDev =
          Math.max(VisionConstants.MULTI_TAG_XY_STD_DEV_COEFFICIENT * d2 / in.tagCount, 0.005);
      rotStdDev = Math.max(VisionConstants.MULTI_TAG_ROT_STD_DEV_COEFFICIENT * d2, 0.05);
    } else {
      xyStdDev = Math.max(VisionConstants.SINGLE_TAG_XY_STD_DEV_COEFFICIENT * d2, 0.05);
      rotStdDev = VisionConstants.VISION_THETA_STD_DEV; // single-tag heading is not reliable
    }
    Matrix<N3, N1> stdDevs = VecBuilder.fill(xyStdDev, xyStdDev, rotStdDev);

    // Score this reading: more tags and closer distance is better, higher ambiguity is worse
    double score = (in.tagCount * 2.0) - (in.avgTagDistance * 0.4) - (in.worstTagAmbiguity * 3.0);

    return new VisionCandidate(pose, in.captureTimestamp, stdDevs, score, in.tagCount);
  }

  /**
   * Logs lines from each camera to its detected tags for AdvantageScope visualization. The array
   * alternates camera pose and tag pose so AdvantageScope can draw them as rays.
   */
  private void logTagRays(int i, String cameraName) {
    if (i >= robotToCameras.length) return;

    Pose3d cameraPose = new Pose3d(drive.getPose()).transformBy(robotToCameras[i]);
    Logger.recordOutput("Vision/" + cameraName + "/CameraPose", cameraPose);

    Pose3d[] tagPoses = inputs[i].visibleTagPoses;
    if (tagPoses.length == 0) {
      Logger.recordOutput("Vision/" + cameraName + "/TagRays", new Pose3d[0]);
      return;
    }

    Pose3d[] rays = new Pose3d[tagPoses.length * 2];
    for (int j = 0; j < tagPoses.length; j++) {
      rays[j * 2] = cameraPose;
      rays[j * 2 + 1] = tagPoses[j];
    }
    Logger.recordOutput("Vision/" + cameraName + "/TagRays", rays);
  }

  private boolean isPoseInsideField(Pose2d pose) {
    final double BUFFER_METERS = 0.5;
    return pose.getX() > -BUFFER_METERS
        && pose.getX() < Constants.FIELD_LENGTH_METERS + BUFFER_METERS
        && pose.getY() > -BUFFER_METERS
        && pose.getY() < Constants.FIELD_WIDTH_METERS + BUFFER_METERS;
  }

  // Holds data for one accepted camera reading to compare against other cameras

  private static class VisionCandidate {
    final Pose2d pose;
    final double timestamp;
    final Matrix<N3, N1> stdDevs;
    final double score;
    final int tagCount;

    VisionCandidate(
        Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs, double score, int tagCount) {
      this.pose = pose;
      this.timestamp = timestamp;
      this.stdDevs = stdDevs;
      this.score = score;
      this.tagCount = tagCount;
    }
  }
}
