package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Pose3d;
import org.littletonrobotics.junction.AutoLog;

/** IO abstraction for a single vision camera (Limelight). One instance per camera. */
public interface VisionIO {
  @AutoLog
  public static class VisionIOInputs {
    public boolean connected = false;
    public boolean hasTarget = false;
    public int tagCount = 0;
    // Robot pose on field in WPILib blue-origin frame
    public double poseX = 0.0; // meters
    public double poseY = 0.0; // meters
    public double poseZ = 0.0; // meters — non-zero if 3D solve is wrong (robot should be on ground)
    public double poseYawDegrees = 0.0; // degrees
    public double latencySeconds = 0.0;
    // FPGA timestamp at which the frame was captured (getFPGATimestamp - latency)
    public double captureTimestamp = 0.0;
    public double tagAmbiguity = 0.0; // average ambiguity from botpose array
    public double worstTagAmbiguity =
        0.0; // max ambiguity across all visible tags (from rawfiducials)
    public double avgTagDistance = 0.0; // meters, average distance to visible tags
    // 3D field-frame poses of each currently visible AprilTag (for visualization)
    public Pose3d[] visibleTagPoses = new Pose3d[0];
  }

  /** Updates the set of loggable inputs. */
  public default void updateInputs(VisionIOInputs inputs) {}

  /**
   * Send the robot's current orientation to the camera for MegaTag2 pose estimation. Must be called
   * every cycle before reading pose data. Pitch and roll allow MegaTag2 to correct for camera tilt
   * when the robot drives over ramps or bumps.
   */
  public default void setRobotOrientation(
      double yawDegrees, double yawRateDegPerSec, double pitchDegrees, double rollDegrees) {}
}
