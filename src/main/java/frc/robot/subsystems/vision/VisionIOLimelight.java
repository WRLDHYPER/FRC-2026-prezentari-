package frc.robot.subsystems.vision;

import edu.wpi.first.networktables.DoubleArrayEntry;
import edu.wpi.first.networktables.DoubleEntry;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.Timer;

/**
 * Vision IO implementation for a Limelight camera using MegaTag2 AprilTag pose estimation over
 * NetworkTables.
 */
public class VisionIOLimelight implements VisionIO {
  private final String name;
  private final NetworkTable table;

  // NT entries for reading pose data
  private final DoubleArrayEntry botposeEntry;
  private final DoubleEntry tvEntry;

  // NT entry for sending robot orientation to Limelight (required for MegaTag2)
  private final DoubleArrayEntry orientationEntry;

  public VisionIOLimelight(String name) {
    this.name = name;
    table = NetworkTableInstance.getDefault().getTable(name);

    // botpose_wpiblue: [x, y, z, roll, pitch, yaw, latency_ms, tagCount, tagSpan, avgDist,
    // avgAmbiguity]
    botposeEntry = table.getDoubleArrayTopic("botpose_wpiblue").getEntry(new double[] {});
    tvEntry = table.getDoubleTopic("tv").getEntry(0.0);
    orientationEntry = table.getDoubleArrayTopic("robot_orientation_set").getEntry(new double[] {});
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    double[] botpose = botposeEntry.get(new double[] {});
    double tv = tvEntry.get(0.0);

    inputs.hasTarget = tv > 0.5;
    // Consider connected if the NT entry has been updated at least once
    inputs.connected = botposeEntry.getLastChange() > 0;

    if (inputs.hasTarget && botpose.length >= 7) {
      inputs.poseX = botpose[0];
      inputs.poseY = botpose[1];
      // botpose[2] = z (ignored for 2D pose estimation)
      // botpose[3,4] = roll, pitch (ignored)
      inputs.poseYawDegrees = botpose[5];
      inputs.latencySeconds = botpose[6] / 1000.0; // convert ms to seconds
      inputs.captureTimestamp = Timer.getFPGATimestamp() - inputs.latencySeconds;

      // Extended botpose_wpiblue array (firmware 2025+):
      // index 7 = tagCount, index 10 = avg ambiguity
      if (botpose.length >= 8) {
        inputs.tagCount = (int) botpose[7];
      }
      if (botpose.length >= 11) {
        inputs.tagAmbiguity = botpose[10];
      }
    } else {
      inputs.tagCount = 0;
      inputs.tagAmbiguity = 0.0;
      inputs.captureTimestamp = Timer.getFPGATimestamp();
    }
  }

  @Override
  public void setRobotOrientation(double yawDegrees, double yawRateDegPerSec) {
    // MegaTag2 requires robot orientation: [yaw, yawRate, pitch, pitchRate, roll, rollRate]
    orientationEntry.set(new double[] {yawDegrees, yawRateDegPerSec, 0.0, 0.0, 0.0, 0.0});
    NetworkTableInstance.getDefault().flush();
  }

  public String getName() {
    return name;
  }
}
