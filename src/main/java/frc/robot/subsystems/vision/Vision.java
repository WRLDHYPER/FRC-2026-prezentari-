package frc.robot.subsystems.vision;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.VisionConstants;
import frc.robot.subsystems.drive.Drive;
import org.littletonrobotics.junction.Logger;

/**
 * Vision subsystem that reads AprilTag pose estimates from Limelight cameras and feeds accepted
 * measurements into the drive's pose estimator via {@link Drive#addVisionMeasurement}.
 */
public class Vision extends SubsystemBase {
  private final Drive drive;
  private final VisionIO[] ios;
  private final VisionIOInputsAutoLogged[] inputs;

  public Vision(Drive drive, VisionIO... ios) {
    this.drive = drive;
    this.ios = ios;
    this.inputs = new VisionIOInputsAutoLogged[ios.length];
    for (int i = 0; i < ios.length; i++) {
      inputs[i] = new VisionIOInputsAutoLogged();
    }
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

      processCamera(i);
    }
  }

  private void processCamera(int i) {
    VisionIOInputsAutoLogged in = inputs[i];

    if (!in.hasTarget) return;
    if (in.tagCount < VisionConstants.MIN_TAG_COUNT) return;
    if (in.tagAmbiguity > VisionConstants.MAX_AMBIGUITY && in.tagCount < 2) return;

    Pose2d visionPose = new Pose2d(in.poseX, in.poseY, Rotation2d.fromDegrees(in.poseYawDegrees));

    // Reject poses that are too far from current odometry estimate (likely false positives)
    double distToOdometry =
        visionPose.getTranslation().getDistance(drive.getPose().getTranslation());
    if (distToOdometry > VisionConstants.MAX_POSE_DISTANCE_METERS) return;

    // Scale standard deviations by distance and tag count
    Matrix<N3, N1> stdDevs;
    if (in.tagCount >= 2) {
      stdDevs =
          VecBuilder.fill(
              VisionConstants.MULTI_TAG_XY_STD_DEV,
              VisionConstants.MULTI_TAG_XY_STD_DEV,
              VisionConstants.MULTI_TAG_THETA_STD_DEV);
    } else {
      stdDevs =
          VecBuilder.fill(
              VisionConstants.SINGLE_TAG_XY_STD_DEV,
              VisionConstants.SINGLE_TAG_XY_STD_DEV,
              VisionConstants.SINGLE_TAG_THETA_STD_DEV);
    }

    drive.addVisionMeasurement(visionPose, in.captureTimestamp, stdDevs);
  }
}
