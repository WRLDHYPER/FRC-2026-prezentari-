package frc.robot.subsystems.vision;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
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
      processCamera(i, cameraName);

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

  private void processCamera(int i, String cameraName) {
    // Skip if an enable supplier exists for this camera and it returns false
    if (i < cameraEnabled.length && cameraEnabled[i] != null && !cameraEnabled[i].getAsBoolean())
      return;

    VisionIOInputsAutoLogged in = inputs[i];

    if (!in.hasTarget) return;
    if (in.tagCount < VisionConstants.MIN_TAG_COUNT) return;
    if (in.tagCount < 2 && in.tagAmbiguity > VisionConstants.MAX_SINGLE_TAG_AMBIGUITY) return;

    Pose2d visionPose = new Pose2d(in.poseX, in.poseY, Rotation2d.fromDegrees(in.poseYawDegrees));
    double now = Timer.getFPGATimestamp();
    boolean isStale = (now - lastVisionUpdateTimestamp) > STALE_SEED_TIMEOUT;

    // Seed odometry directly when we have no prior fix or vision has been absent too long.
    // This bypasses the distance filter that would otherwise reject the large correction.
    if (!hasSeededFromVision || isStale) {
      drive.setPose(visionPose);
      hasSeededFromVision = true;
      lastVisionUpdateTimestamp = now;
      lastCameraUpdateTimestamp[i] = now;
      Logger.recordOutput("Vision/Seeded", true);
      return;
    }

    Logger.recordOutput("Vision/Seeded", false);

    // Reject poses that are too far from current odometry estimate (likely false positives)
    double distToOdometry =
        visionPose.getTranslation().getDistance(drive.getPose().getTranslation());
    if (distToOdometry > VisionConstants.MAX_POSE_DISTANCE_METERS) return;

    // Distance-scaled noise model: xyStdDev = COEFFICIENT * (avgTagDistance² / tagCount)
    // Quadratically scales uncertainty with range, matching how pixel noise → position error grows.
    // Clamp distance to detection range ceiling before applying formula.
    double clampedDist = Math.min(in.avgTagDistance, VisionConstants.MAX_TAG_DISTANCE_FOR_STD_DEV);
    Matrix<N3, N1> stdDevs;
    if (in.tagCount >= 2) {
      double xyStdDev =
          VisionConstants.MULTI_TAG_XY_STD_DEV_COEFFICIENT
              * (clampedDist * clampedDist)
              / in.tagCount;
      stdDevs = VecBuilder.fill(xyStdDev, xyStdDev, VisionConstants.VISION_THETA_STD_DEV);
    } else {
      double xyStdDev =
          VisionConstants.SINGLE_TAG_XY_STD_DEV_COEFFICIENT * (clampedDist * clampedDist);
      stdDevs = VecBuilder.fill(xyStdDev, xyStdDev, VisionConstants.VISION_THETA_STD_DEV);
    }
    Logger.recordOutput("Vision/" + cameraName + "/XYStdDev", stdDevs.get(0, 0));
    Logger.recordOutput("Vision/" + cameraName + "/AvgTagDist", clampedDist);

    drive.addVisionMeasurement(visionPose, in.captureTimestamp, stdDevs);
    lastVisionUpdateTimestamp = now;
    lastCameraUpdateTimestamp[i] = now;
  }
}
