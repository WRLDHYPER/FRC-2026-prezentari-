package frc.robot.subsystems.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.networktables.DoubleArrayEntry;
import edu.wpi.first.networktables.DoubleEntry;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import java.util.ArrayList;
import java.util.List;

/**
 * Vision IO implementation for a Limelight camera using MegaTag2 AprilTag pose estimation over
 * NetworkTables.
 */
public class VisionIOLimelight implements VisionIO {
  // Used to look up tag positions for visualization only
  private static final AprilTagFieldLayout FIELD_LAYOUT;

  static {
    AprilTagFieldLayout layout = null;
    try {
      layout = AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);
    } catch (Exception e) {
      DriverStation.reportWarning(
          "[VisionIOLimelight] Failed to load AprilTag layout: " + e.getMessage(), false);
    }
    FIELD_LAYOUT = layout;
  }

  // Each tag in rawfiducials has 7 values: id, txnc, tync, ta, distCam, distRobot, ambiguity
  private static final int RAW_FIDUCIALS_STRIDE = 7;

  // Reused empty array to avoid creating a new one on every NetworkTables read
  private static final double[] EMPTY_DOUBLE_ARRAY = {};

  private final String name;
  private final NetworkTable table;

  // NetworkTables entries for reading pose data
  private final DoubleArrayEntry botposeEntry;
  private final DoubleEntry tvEntry;
  // Per-tag data array from the Limelight
  private final DoubleArrayEntry rawFiducialsEntry;

  // NT entry for sending robot orientation to Limelight (needed for MegaTag2)
  private final DoubleArrayEntry orientationEntry;

  // Track the NT "last change" timestamp to detect stale data between cycles
  private long lastBotposeChangeUs = -1;

  // Reused buffers to avoid allocations every loop
  private final double[] orientationBuf = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  private final List<Pose3d> tagPosesBuf = new ArrayList<>();

  public VisionIOLimelight(String name) {
    this.name = name;
    table = NetworkTableInstance.getDefault().getTable(name);

    // botpose_wpiblue contains: x, y, z, roll, pitch, yaw, latency_ms, tagCount, tagSpan, avgDist,
    // avgAmbiguity
    botposeEntry = table.getDoubleArrayTopic("botpose_wpiblue").getEntry(new double[] {});
    tvEntry = table.getDoubleTopic("tv").getEntry(0.0);
    rawFiducialsEntry = table.getDoubleArrayTopic("rawfiducials").getEntry(new double[] {});
    orientationEntry = table.getDoubleArrayTopic("robot_orientation_set").getEntry(new double[] {});
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    double[] botpose = botposeEntry.get(EMPTY_DOUBLE_ARRAY);
    double tv = tvEntry.get(0.0);

    // Reject data if the NT entry hasn't changed since our last read — the Limelight hasn't
    // published a new frame. This prevents frozen values (camera glitch, match-to-match NT
    // persistence) from being treated as fresh current-cycle data.
    long currentChangeUs = botposeEntry.getLastChange();
    boolean isNewFrame = currentChangeUs != lastBotposeChangeUs;
    lastBotposeChangeUs = currentChangeUs;

    inputs.hasTarget = tv > 0.5 && isNewFrame;
    // If the entry has ever been updated, the Limelight is connected
    inputs.connected = botposeEntry.getLastChange() > 0;

    if (inputs.hasTarget && botpose.length >= 7) {
      inputs.poseX = botpose[0];
      inputs.poseY = botpose[1];
      inputs.poseZ =
          botpose[2]; // read Z for plausibility check — should be near 0 for ground robot
      inputs.poseYawDegrees = botpose[5];
      inputs.latencySeconds = botpose[6] / 1000.0; // ms to seconds
      inputs.captureTimestamp = Timer.getFPGATimestamp() - inputs.latencySeconds;

      // Extended array: index 7 = tagCount, index 9 = avgDist, index 10 = avgAmbiguity
      if (botpose.length >= 8) {
        inputs.tagCount = (int) botpose[7];
      }
      if (botpose.length >= 10) {
        inputs.avgTagDistance = botpose[9];
      }
      if (botpose.length >= 11) {
        inputs.tagAmbiguity = botpose[10];
      }
    } else {
      inputs.tagCount = 0;
      inputs.tagAmbiguity = 0.0;
      inputs.avgTagDistance = 0.0;
      inputs.captureTimestamp = Timer.getFPGATimestamp();
    }

    // Read raw fiducials and find the worst ambiguity. Also grab tag poses for visualization.
    double[] raw = rawFiducialsEntry.get(EMPTY_DOUBLE_ARRAY);
    // Default to worst-case ambiguity. Only lower it when actual rawfiducials data is present.
    // If rawfiducials is empty (NT not yet updated, camera glitch) the value stays at 1.0
    // and correctly fails the ambiguity filter rather than passing as "perfect."
    double worstAmbiguity = 1.0;
    tagPosesBuf.clear();
    for (int i = 0; i + RAW_FIDUCIALS_STRIDE <= raw.length; i += RAW_FIDUCIALS_STRIDE) {
      worstAmbiguity = Math.max(worstAmbiguity, raw[i + 6]); // index 6 = ambiguity
      if (FIELD_LAYOUT != null) {
        int id = (int) raw[i];
        FIELD_LAYOUT.getTagPose(id).ifPresent(tagPosesBuf::add);
      }
    }
    inputs.worstTagAmbiguity = worstAmbiguity;
    inputs.visibleTagPoses =
        FIELD_LAYOUT != null ? tagPosesBuf.toArray(new Pose3d[tagPosesBuf.size()]) : new Pose3d[0];
  }

  @Override
  public void setRobotOrientation(
      double yawDegrees, double yawRateDegPerSec, double pitchDegrees, double rollDegrees) {
    // MegaTag2 needs [yaw, yawRate, pitch, pitchRate, roll, rollRate].
    // Sending pitch and roll helps it correct for camera tilt on ramps.
    orientationBuf[0] = yawDegrees;
    orientationBuf[1] = yawRateDegPerSec;
    orientationBuf[2] = pitchDegrees;
    // orientationBuf[3] = pitchRate (not available, leave 0)
    orientationBuf[4] = rollDegrees;
    // orientationBuf[5] = rollRate (not available, leave 0)
    orientationEntry.set(orientationBuf);
  }

  public String getName() {
    return name;
  }
}
