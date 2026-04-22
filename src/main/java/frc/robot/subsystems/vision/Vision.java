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
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.IntegerPublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.constants.Constants;
import frc.robot.constants.Constants.Mode;
import frc.robot.constants.VisionConstants;
import frc.robot.subsystems.drive.Drive;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;

/**
 * Vision subsystem that reads AprilTag pose estimates from Limelight cameras and feeds accepted
 * measurements into the drive's pose estimator via {@link Drive#addVisionMeasurement}.
 *
 * <p>Each cycle, all enabled cameras are evaluated and the single best-scoring candidate is
 * submitted to the pose estimator. This prevents cameras from fighting each other and eliminates
 * jitter caused by accepting lower-quality measurements alongside good ones.
 */
public class Vision extends SubsystemBase {
  // How long (seconds) without an accepted vision measurement before odometry is re-seeded.
  private static final double STALE_SEED_TIMEOUT = 3.0;

  private final Drive drive;
  private final VisionIO[] ios;
  private final VisionIOInputsAutoLogged[] inputs;
  // Per-camera enable suppliers. null entry or out-of-bounds index means always enabled.
  private final BooleanSupplier[] cameraEnabled;
  // Robot-to-camera transforms for ray visualization. May be shorter than ios.length.
  private final Transform3d[] robotToCameras;

  // Odometry seeding state
  private boolean hasSeededFromVision = false;
  private double lastVisionUpdateTimestamp = 0.0;

  // Per-camera last-accepted-measurement timestamp for staleness display
  private final double[] lastCameraUpdateTimestamp;

  // Targeted NT4 publishers for dashboard (REAL mode only)
  private final BooleanPublisher[] ntCamConnected;
  private final BooleanPublisher[] ntCamHasTarget;
  private final IntegerPublisher[] ntCamTagCount;
  private final DoublePublisher[] ntCamLatency;
  private final DoublePublisher[] ntCamTimeSinceUpdate;
  private final BooleanPublisher[] ntCamIsStale;

  /**
   * @param drive Drive subsystem (receives accepted vision measurements).
   * @param cameraEnabled Per-camera enable suppliers (indexed to match ios). A null entry means
   *     always enabled. Pass an empty array to enable all cameras.
   * @param robotToCameras Per-camera robot-to-camera transforms for ray visualization. Pass an
   *     empty array to skip ray logging.
   * @param ios One VisionIO per camera, in order: left, right, front, back.
   */
  public Vision(
      Drive drive, BooleanSupplier[] cameraEnabled, Transform3d[] robotToCameras, VisionIO... ios) {
    this.drive = drive;
    this.ios = ios;
    this.cameraEnabled = cameraEnabled;
    this.robotToCameras = robotToCameras;
    this.inputs = new VisionIOInputsAutoLogged[ios.length];
    for (int i = 0; i < ios.length; i++) {
      inputs[i] = new VisionIOInputsAutoLogged();
    }

    lastCameraUpdateTimestamp = new double[ios.length];

    if (Constants.currentMode == Mode.REAL) {
      NetworkTableInstance nt = NetworkTableInstance.getDefault();
      ntCamConnected = new BooleanPublisher[ios.length];
      ntCamHasTarget = new BooleanPublisher[ios.length];
      ntCamTagCount = new IntegerPublisher[ios.length];
      ntCamLatency = new DoublePublisher[ios.length];
      ntCamTimeSinceUpdate = new DoublePublisher[ios.length];
      ntCamIsStale = new BooleanPublisher[ios.length];
      for (int i = 0; i < ios.length; i++) {
        String name =
            i < VisionConstants.LIMELIGHT_NAMES.length
                ? VisionConstants.LIMELIGHT_NAMES[i]
                : "Camera" + i;
        String prefix = "Vision/" + name + "/";
        ntCamConnected[i] = nt.getBooleanTopic(prefix + "connected").publish();
        ntCamHasTarget[i] = nt.getBooleanTopic(prefix + "hasTarget").publish();
        ntCamTagCount[i] = nt.getIntegerTopic(prefix + "tagCount").publish();
        ntCamLatency[i] = nt.getDoubleTopic(prefix + "latencySeconds").publish();
        ntCamTimeSinceUpdate[i] = nt.getDoubleTopic(prefix + "timeSinceLastUpdate").publish();
        ntCamIsStale[i] = nt.getBooleanTopic(prefix + "isStale").publish();
      }
    } else {
      ntCamConnected = null;
      ntCamHasTarget = null;
      ntCamTagCount = null;
      ntCamLatency = null;
      ntCamTimeSinceUpdate = null;
      ntCamIsStale = null;
    }
  }

  /**
   * Convenience overload that enables all cameras and skips ray logging (used for REPLAY stubs).
   */
  public Vision(Drive drive, VisionIO... ios) {
    this(drive, new BooleanSupplier[0], new Transform3d[0], ios);
  }

  @Override
  public void periodic() {
    double headingDeg = drive.getRotation().getDegrees();

    // Compute robot motion state once — used by all camera filters this cycle.
    ChassisSpeeds speeds = drive.getChassisSpeeds();
    double robotSpeed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
    double omega = speeds.omegaRadiansPerSecond;
    Pose2d currentPose = drive.getPose();

    VisionCandidate bestCandidate = null;

    for (int i = 0; i < ios.length; i++) {
      // Send robot heading to each Limelight before reading pose (required for MegaTag2)
      ios[i].setRobotOrientation(headingDeg, 0.0);

      ios[i].updateInputs(inputs[i]);
      String cameraName =
          i < VisionConstants.LIMELIGHT_NAMES.length
              ? VisionConstants.LIMELIGHT_NAMES[i]
              : "Camera" + i;
      Logger.processInputs("Vision/" + cameraName, inputs[i]);

      logTagRays(i, cameraName);

      // Skip if an enable supplier exists for this camera and it returns false
      if (i < cameraEnabled.length && cameraEnabled[i] != null && !cameraEnabled[i].getAsBoolean())
        continue;

      bestCandidate = evaluateCamera(i, cameraName, omega, robotSpeed, currentPose, bestCandidate);

      // Publish bare-minimum camera status to NT4 (REAL mode only)
      if (Constants.currentMode == Mode.REAL) {
        double timeSince = Timer.getFPGATimestamp() - lastCameraUpdateTimestamp[i];
        ntCamConnected[i].set(inputs[i].connected);
        ntCamHasTarget[i].set(inputs[i].hasTarget);
        ntCamTagCount[i].set(inputs[i].tagCount);
        ntCamLatency[i].set(inputs[i].latencySeconds);
        ntCamTimeSinceUpdate[i].set(timeSince);
        ntCamIsStale[i].set(timeSince > STALE_SEED_TIMEOUT);
      }
    }

    // Act on the best camera measurement for this cycle.
    double now = Timer.getFPGATimestamp();
    Logger.recordOutput("Vision/HasBestCandidate", bestCandidate != null);

    if (bestCandidate != null) {
      boolean isStale = (now - lastVisionUpdateTimestamp) > STALE_SEED_TIMEOUT;

      if (!hasSeededFromVision || isStale) {
        // Seed directly — bypasses distance filter for large initial corrections.
        drive.setPose(bestCandidate.pose);
        hasSeededFromVision = true;
        Logger.recordOutput("Vision/Seeded", true);
      } else {
        Logger.recordOutput("Vision/Seeded", false);
        drive.addVisionMeasurement(
            bestCandidate.pose, bestCandidate.timestamp, bestCandidate.stdDevs);
      }

      lastVisionUpdateTimestamp = now;
      lastCameraUpdateTimestamp[bestCandidate.cameraIndex] = now;
    } else {
      Logger.recordOutput("Vision/Seeded", false);
    }
  }

  /**
   * Evaluates one camera's inputs against all filters and returns the better of the current best
   * candidate and this camera's measurement. Returns {@code currentBest} unchanged on any
   * rejection.
   */
  private VisionCandidate evaluateCamera(
      int i,
      String cameraName,
      double omega,
      double robotSpeed,
      Pose2d currentPose,
      VisionCandidate currentBest) {

    VisionIOInputsAutoLogged in = inputs[i];

    if (!in.hasTarget || in.tagCount == 0) return currentBest;

    Pose2d pose = new Pose2d(in.poseX, in.poseY, Rotation2d.fromDegrees(in.poseYawDegrees));

    // Reject poses outside field bounds
    if (!isPoseInsideField(pose)) return currentBest;

    // Reject during fast rotation — MegaTag2 heading correction is sensitive to yaw rate
    if (Math.abs(omega) > VisionConstants.MAX_VISION_OMEGA_RAD_PER_SEC) return currentBest;

    // Reject during fast movement — reduces motion-blur and latency-induced position error
    if (robotSpeed > VisionConstants.MAX_VISION_SPEED_MPS) return currentBest;

    // Per-tag-count distance limits
    if (in.tagCount < 2 && in.avgTagDistance > VisionConstants.MAX_SINGLE_TAG_DISTANCE_M)
      return currentBest;
    if (in.tagCount >= 2 && in.avgTagDistance > VisionConstants.MAX_MULTI_TAG_DISTANCE_M)
      return currentBest;

    // Ambiguity limits
    if (in.tagCount < 2 && in.tagAmbiguity > VisionConstants.MAX_SINGLE_TAG_AMBIGUITY)
      return currentBest;
    if (in.tagCount >= 2 && in.tagAmbiguity > VisionConstants.MAX_MULTI_TAG_AMBIGUITY)
      return currentBest;

    // Plausibility check: reject poses that are implausibly far from where we were at capture time
    if (hasSeededFromVision) {
      double timeSinceLastVision = Timer.getFPGATimestamp() - lastVisionUpdateTimestamp;
      boolean isStale = timeSinceLastVision > STALE_SEED_TIMEOUT;

      Pose2d poseAtCapture = drive.samplePoseAt(in.captureTimestamp).orElse(currentPose);
      double distFromCapture = pose.getTranslation().getDistance(poseAtCapture.getTranslation());

      double speedBuffer = robotSpeed * 0.05;
      double maxJump =
          (in.tagCount >= 2
                  ? VisionConstants.MAX_PLAUSIBLE_JUMP_MULTI
                  : VisionConstants.MAX_PLAUSIBLE_JUMP_SINGLE)
              + speedBuffer;

      if (!isStale && distFromCapture > maxJump) return currentBest;
      // When stale, allow single-tag up to 2 m (large correction still sanity-checked)
      if (isStale && in.tagCount < 2 && distFromCapture > 2.0) return currentBest;
    }

    // Compute distance-scaled noise model
    double clampedDist = Math.min(in.avgTagDistance, VisionConstants.MAX_TAG_DISTANCE_FOR_STD_DEV);
    double xyStdDev;
    if (in.tagCount >= 2) {
      xyStdDev =
          VisionConstants.MULTI_TAG_XY_STD_DEV_COEFFICIENT
              * (clampedDist * clampedDist)
              / in.tagCount;
    } else {
      xyStdDev = VisionConstants.SINGLE_TAG_XY_STD_DEV_COEFFICIENT * (clampedDist * clampedDist);
    }
    xyStdDev = Math.max(xyStdDev, 0.05);
    Matrix<N3, N1> stdDevs =
        VecBuilder.fill(xyStdDev, xyStdDev, VisionConstants.VISION_THETA_STD_DEV);

    Logger.recordOutput("Vision/" + cameraName + "/XYStdDev", xyStdDev);
    Logger.recordOutput("Vision/" + cameraName + "/AvgTagDist", clampedDist);

    // Score: prefer more tags, closer distance, lower ambiguity
    double score = (in.tagCount * 2.0) - (in.avgTagDistance * 0.4) - (in.tagAmbiguity * 3.0);

    if (currentBest == null || score > currentBest.score) {
      return new VisionCandidate(pose, in.captureTimestamp, stdDevs, score, in.tagCount, i);
    }

    return currentBest;
  }

  /**
   * Logs camera-to-tag ray pairs as a {@code Pose3d[]} for AdvantageScope visualization. The array
   * alternates [cameraPose, tagPose, cameraPose, tagPose, ...] so that configuring it as a
   * "Trajectory" in AdvantageScope draws lines from the camera to each detected tag.
   */
  private void logTagRays(int i, String cameraName) {
    if (i >= robotToCameras.length) return;

    Pose3d[] tagPoses = inputs[i].visibleTagPoses;
    if (tagPoses.length == 0) {
      Logger.recordOutput("Vision/" + cameraName + "/TagRays", new Pose3d[0]);
      return;
    }

    Pose3d cameraPose = new Pose3d(drive.getPose()).transformBy(robotToCameras[i]);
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

  // ---------------------------------------------------------------------------
  // Internal record
  // ---------------------------------------------------------------------------

  private static class VisionCandidate {
    final Pose2d pose;
    final double timestamp;
    final Matrix<N3, N1> stdDevs;
    final double score;
    final int tagCount;
    final int cameraIndex;

    VisionCandidate(
        Pose2d pose,
        double timestamp,
        Matrix<N3, N1> stdDevs,
        double score,
        int tagCount,
        int cameraIndex) {
      this.pose = pose;
      this.timestamp = timestamp;
      this.stdDevs = stdDevs;
      this.score = score;
      this.tagCount = tagCount;
      this.cameraIndex = cameraIndex;
    }
  }
}
