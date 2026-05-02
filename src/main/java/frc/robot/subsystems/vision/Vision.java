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

  // Odometry seeding state
  private boolean hasSeededFromVision = false;
  private double lastVisionUpdateTimestamp = 0.0;

  /**
   * Marks vision as already seeded, for example when PathPlanner resets the pose at auto start.
   * This lets vision start contributing corrections right away without overwriting the preset pose.
   */
  public void markSeeded() {
    hasSeededFromVision = true;
    lastVisionUpdateTimestamp = Timer.getFPGATimestamp();
  }

  /**
   * @param drive The drive subsystem that receives the vision measurements.
   * @param robotToCameras Robot-to-camera transforms for drawing rays. Pass empty array to skip.
   * @param ios One VisionIO per camera, in order: left, right, back.
   */
  public Vision(Drive drive, Transform3d[] robotToCameras, VisionIO... ios) {
    this.drive = drive;
    this.ios = ios;
    this.robotToCameras = robotToCameras;
    this.inputs = new VisionIOInputsAutoLogged[ios.length];
    for (int i = 0; i < ios.length; i++) {
      inputs[i] = new VisionIOInputsAutoLogged();
    }
  }

  /** Convenience overload that skips ray logging (used for REPLAY stubs). */
  public Vision(Drive drive, VisionIO... ios) {
    this(drive, new Transform3d[0], ios);
  }

  @Override
  public void periodic() {
    ChassisSpeeds speeds = drive.getChassisSpeeds();
    double robotSpeed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
    double omega = speeds.omegaRadiansPerSecond;
    Pose2d currentPose = drive.getPose();
    double now = Timer.getFPGATimestamp();

    int candidateCount = 0;
    VisionCandidate bestCandidate = null;

    for (int i = 0; i < ios.length; i++) {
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

    Logger.recordOutput("Vision/CandidateCount", candidateCount);

    if (bestCandidate != null) {
      Logger.recordOutput("Vision/BestScore", bestCandidate.score);

      if (!hasSeededFromVision) {
        // First seed: only hard-reset when we have a solid multi-tag reading.
        if (bestCandidate.tagCount >= 2
            && bestCandidate.score >= VisionConstants.MIN_RESEED_SCORE) {
          drive.setPose(bestCandidate.pose);
          hasSeededFromVision = true;
          lastVisionUpdateTimestamp = now;
        }
      } else {
        boolean isStale =
            (now - lastVisionUpdateTimestamp) > VisionConstants.STALE_SEED_TIMEOUT_SECONDS;
        boolean odometryBad = !isPoseInsideField(currentPose);

        // Hard-reset when vision has been lost for too long OR odometry has gone outside the field.
        // In both cases the pose estimator is in a bad state and a soft correction won't fix it.
        boolean shouldReseed =
            (isStale || odometryBad)
                && bestCandidate.tagCount >= 2
                && bestCandidate.score >= VisionConstants.MIN_RESEED_SCORE;

        if (shouldReseed) {
          drive.setPose(bestCandidate.pose);
        } else {
          // Normal correction — submit as a soft measurement with noise covariance.
          drive.addVisionMeasurement(
              bestCandidate.pose, bestCandidate.timestamp, bestCandidate.stdDevs);
        }
        lastVisionUpdateTimestamp = now;
      }
    }

    // Log and alert whenever the estimated pose goes outside the field.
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

    // Reject if MegaTag2 3D solve placed the robot off the ground (corrupted solve).
    if (Math.abs(in.poseZ) > VisionConstants.MAX_POSE_Z_METERS) return null;

    // Emergency recovery: odometry is outside the field OR vision has been stale for too long.
    // In either case relax ambiguity and speed/omega filters so recovery can actually fire.
    boolean isStaleForEmergency =
        hasSeededFromVision
            && (now - lastVisionUpdateTimestamp) > VisionConstants.STALE_SEED_TIMEOUT_SECONDS;
    boolean odometryBad = !isPoseInsideField(currentPose);
    boolean emergencyRecovery = (isStaleForEmergency || odometryBad) && in.tagCount >= 2;

    // Reject if rotating too fast — MegaTag2 accuracy drops with yaw rate.
    // Skip this check if odometry is bad: we need vision to recover, even if slightly noisy.
    if (!odometryBad && Math.abs(omega) > VisionConstants.MAX_VISION_OMEGA_RAD_PER_SEC) return null;

    // Reject if moving too fast — camera blur and timing lag degrade accuracy.
    // Skip this check if odometry is bad for the same reason.
    if (!odometryBad && robotSpeed > VisionConstants.MAX_VISION_SPEED_MPS) return null;

    // Per-tag-count distance limits.
    // Single-tag distance always applies — single-tag is too noisy at long range even for recovery.
    // Multi-tag distance is bypassed when odometry is outside the field so we can recover even
    // when the robot is far from its nearest visible tags.
    if (in.tagCount < 2 && in.avgTagDistance > VisionConstants.MAX_SINGLE_TAG_DISTANCE_M)
      return null;
    if (!odometryBad
        && in.tagCount >= 2
        && in.avgTagDistance > VisionConstants.MAX_MULTI_TAG_DISTANCE_M) return null;

    // Check ambiguity using the worst tag, not the average.
    // Skip in emergency recovery — if we're outside the field or stale, ambiguity filtering would
    // prevent recovery (the stale hard-reset needs a non-null candidate to fire).
    if (!emergencyRecovery) {
      if (in.tagCount < 2 && in.worstTagAmbiguity > VisionConstants.MAX_SINGLE_TAG_AMBIGUITY)
        return null;
      if (in.tagCount >= 2 && in.worstTagAmbiguity > VisionConstants.MAX_MULTI_TAG_AMBIGUITY)
        return null;
    }

    // Reject the pose if it is too far from our odometry position at the time the image was taken.
    // Skip entirely when odometry is outside the field — poseAtCapture would be the wrong odometry
    // pose, so distFromCapture would be huge and block recovery.
    if (hasSeededFromVision && !odometryBad) {
      boolean isStale =
          (now - lastVisionUpdateTimestamp) > VisionConstants.STALE_SEED_TIMEOUT_SECONDS;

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
    }

    // Set trust values based on tag distance (farther tags are less trustworthy)
    double clampedDist = Math.min(in.avgTagDistance, VisionConstants.MAX_TAG_DISTANCE_FOR_STD_DEV);
    double d2 = clampedDist * clampedDist;
    double xyStdDev;
    double rotStdDev;
    if (in.tagCount >= 2) {
      xyStdDev = Math.max(VisionConstants.MULTI_TAG_XY_STD_DEV_COEFFICIENT * d2, 0.02);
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
    return pose.getX() > 0.0
        && pose.getX() < Constants.FIELD_LENGTH_METERS
        && pose.getY() > 0.0
        && pose.getY() < Constants.FIELD_WIDTH_METERS;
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
