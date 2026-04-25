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
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.constants.Constants;
import frc.robot.constants.VisionConstants;
import frc.robot.subsystems.drive.Drive;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;

/**
 * Vision subsystem that reads AprilTag pose estimates from Limelight cameras and feeds accepted
 * measurements into the drive's pose estimator via {@link Drive#addVisionMeasurement}.
 *
 * <p>Each cycle, the highest-scoring camera that passes all quality filters is submitted as a
 * single Kalman update. Hard reseeds (setPose) are only triggered on the first seed or after a
 * stale timeout, and require a high-quality multi-tag measurement.
 */
public class Vision extends SubsystemBase {

  private final Drive drive;
  private final VisionIO[] ios;
  private final VisionIOInputsAutoLogged[] inputs;
  // Robot-to-camera transforms for ray visualization. May be shorter than ios.length.
  private final Transform3d[] robotToCameras;
  // Supplier that returns true while a ShootCommand is running.
  private final BooleanSupplier isShooting;

  // Odometry seeding state
  private boolean hasSeededFromVision = false;
  private double lastVisionUpdateTimestamp = 0.0;

  /**
   * Marks vision as already seeded from an external source (e.g. PathPlanner pose reset at auto
   * start). This allows Vision to immediately contribute Kalman corrections without waiting for a
   * high-quality multi-tag forced reseed.
   */
  public void markSeeded() {
    hasSeededFromVision = true;
    lastVisionUpdateTimestamp = Timer.getFPGATimestamp();
  }

  /**
   * @param drive Drive subsystem (receives accepted vision measurements).
   * @param isShooting Returns true while a ShootCommand is running. When true the back camera is
   *     re-evaluated with the yaw-rate filter bypassed so it can contribute even while the heading
   *     PID is still converging toward the hub.
   * @param robotToCameras Per-camera robot-to-camera transforms for ray visualization. Pass an
   *     empty array to skip ray logging.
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

  /** Overload without isShooting — back camera shoot-reseed disabled. */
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

    // Compute robot motion state once — used by all camera filters this cycle.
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
      // Send full robot orientation to each Limelight before reading pose (required for MegaTag2).
      // Pitch and roll allow MegaTag2 to correct its 3D→2D projection when the robot tilts on
      // a ramp or bump — without these, MegaTag2 assumes the robot is flat and outputs a wrong
      // pose.
      ios[i].setRobotOrientation(headingDeg, yawRateDegPerSec, pitchDeg, rollDeg);

      ios[i].updateInputs(inputs[i]);
      String cameraName =
          i < VisionConstants.LIMELIGHT_NAMES.length
              ? VisionConstants.LIMELIGHT_NAMES[i]
              : "Camera" + i;
      logTagRays(i, cameraName);

      VisionCandidate candidate = evaluateCamera(i, omega, robotSpeed, currentPose, now);
      if (candidate != null) {
        candidateCount++;
        if (bestCandidate == null || candidate.score > bestCandidate.score) {
          bestCandidate = candidate;
        }
      }
    }

    // Shoot-mode reseed: while a ShootCommand is active, the back limelight faces the hub
    // and typically sees ≥2 hub AprilTags at close range. Re-evaluate it with omega = 0 so
    // the yaw-rate filter doesn't block it while the heading PID is still converging.
    // All other quality gates (field bounds, distance, ambiguity, plausibility) still apply.
    boolean shootReseedApplied = false;
    if (isShooting.getAsBoolean() && VisionConstants.BACK_CAMERA_INDEX < ios.length) {
      VisionCandidate shootCandidate =
          evaluateCamera(VisionConstants.BACK_CAMERA_INDEX, 0.0, robotSpeed, currentPose, now);
      if (shootCandidate != null) {
        // Back camera during shooting is the highest-quality source — prefer it over any
        // other candidate that may have slipped through the normal pipeline.
        bestCandidate = shootCandidate;
        shootReseedApplied = true;
      }
    }
    Logger.recordOutput("Vision/ShootReseedApplied", shootReseedApplied);

    if (bestCandidate != null) {
      boolean isStale =
          (now - lastVisionUpdateTimestamp) > VisionConstants.STALE_SEED_TIMEOUT_SECONDS;
      // Only reseed when we have a high-quality multi-tag measurement. This prevents a noisy
      // single-tag read from snapping the pose estimator to a wrong position.
      boolean highQuality =
          bestCandidate.tagCount >= 2 && bestCandidate.score >= VisionConstants.MIN_RESEED_SCORE;
      boolean forceReseed = (!hasSeededFromVision || isStale) && highQuality;

      double distFromOdometry =
          bestCandidate.pose.getTranslation().getDistance(currentPose.getTranslation());
      Logger.recordOutput("Vision/BestCandidateDistFromOdometry", distFromOdometry);
      Logger.recordOutput("Vision/ForcedReseed", forceReseed);
      Logger.recordOutput("Vision/CandidateCount", candidateCount);
      Logger.recordOutput("Vision/BestScore", bestCandidate.score);

      if (forceReseed) {
        // Snap to best measurement — skip Kalman updates this cycle to avoid pulling
        // the freshly-reset pose back toward stale estimates.
        drive.setPose(bestCandidate.pose);
        hasSeededFromVision = true;
        lastVisionUpdateTimestamp = now;
      } else if (hasSeededFromVision) {
        // Submit only the highest-scoring camera to avoid conflicting Kalman updates.
        drive.addVisionMeasurement(
            bestCandidate.pose, bestCandidate.timestamp, bestCandidate.stdDevs);
        lastVisionUpdateTimestamp = now;
      }
      // If not yet seeded and not high-quality: skip — don't corrupt a zero-initialized pose.
    }
  }

  /**
   * Evaluates one camera's inputs against all filters. Returns a {@link VisionCandidate} if the
   * measurement passes all checks, or {@code null} if it should be rejected.
   */
  private VisionCandidate evaluateCamera(
      int i, double omega, double robotSpeed, Pose2d currentPose, double now) {

    VisionIOInputsAutoLogged in = inputs[i];

    if (!in.hasTarget || in.tagCount == 0) return null;

    Pose2d pose = new Pose2d(in.poseX, in.poseY, Rotation2d.fromDegrees(in.poseYawDegrees));

    // Reject poses outside field bounds
    if (!isPoseInsideField(pose)) return null;

    // Reject during fast rotation — MegaTag2 heading correction is sensitive to yaw rate
    if (Math.abs(omega) > VisionConstants.MAX_VISION_OMEGA_RAD_PER_SEC) return null;

    // Reject during fast movement — reduces motion-blur and latency-induced position error
    if (robotSpeed > VisionConstants.MAX_VISION_SPEED_MPS) return null;

    // Per-tag-count distance limits
    if (in.tagCount < 2 && in.avgTagDistance > VisionConstants.MAX_SINGLE_TAG_DISTANCE_M)
      return null;
    if (in.tagCount >= 2 && in.avgTagDistance > VisionConstants.MAX_MULTI_TAG_DISTANCE_M)
      return null;

    // Ambiguity limits — use worst-case (max across all tags), not average
    if (in.tagCount < 2 && in.worstTagAmbiguity > VisionConstants.MAX_SINGLE_TAG_AMBIGUITY)
      return null;
    if (in.tagCount >= 2 && in.worstTagAmbiguity > VisionConstants.MAX_MULTI_TAG_AMBIGUITY)
      return null;

    // Plausibility check: reject poses that are implausibly far from where we were at capture time
    if (hasSeededFromVision) {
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
      // When stale, allow single-tag up to 2 m (large correction still sanity-checked)
      if (isStale && in.tagCount < 2 && distFromCapture > 2.0) return null;
    }

    // Compute distance-scaled noise model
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
      rotStdDev = VisionConstants.VISION_THETA_STD_DEV; // never trust single-tag heading
    }
    Matrix<N3, N1> stdDevs = VecBuilder.fill(xyStdDev, xyStdDev, rotStdDev);

    // Score: prefer more tags, closer distance, lower worst-case ambiguity
    double score = (in.tagCount * 2.0) - (in.avgTagDistance * 0.4) - (in.worstTagAmbiguity * 3.0);

    return new VisionCandidate(pose, in.captureTimestamp, stdDevs, score, in.tagCount);
  }

  /**
   * Logs camera-to-tag ray pairs as a {@code Pose3d[]} for AdvantageScope visualization. The array
   * alternates [cameraPose, tagPose, cameraPose, tagPose, ...] so that configuring it as a
   * "Trajectory" in AdvantageScope draws lines from the camera to each detected tag.
   */
  private void logTagRays(int i, String cameraName) {
    if (i >= robotToCameras.length) return;

    Pose3d[] tagPoses = inputs[i].visibleTagPoses;
    if (tagPoses.length == 0) return;

    Pose3d cameraPose = new Pose3d(drive.getPose()).transformBy(robotToCameras[i]);
    Pose3d[] rays = new Pose3d[tagPoses.length * 2];
    for (int j = 0; j < tagPoses.length; j++) {
      rays[j * 2] = cameraPose;
      rays[j * 2 + 1] = tagPoses[j];
    }
  }

  private boolean isPoseInsideField(Pose2d pose) {
    return pose.getX() > 0.0
        && pose.getX() < Constants.FIELD_LENGTH_METERS
        && pose.getY() > 0.0
        && pose.getY() < Constants.FIELD_WIDTH_METERS;
  }

  // ---------------------------------------------------------------------------
  // Internal record
  // ---------------------------------------------------------------------------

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
