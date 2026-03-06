package frc.robot;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;

public final class Constants {
    public static final String kCanBus = "ctre";
    public static final Pose2d kBlueHubPose = new Pose2d(4.6, 4.05, new Rotation2d(0));
    public static final Pose2d kRedHubPose = new Pose2d(11.9, 4.05, new Rotation2d(0));
    private final static AprilTagFieldLayout layout =
        AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltAndymark);
    public final static double kFieldLength = layout.getFieldLength();
    public final static double kFieldWidth = layout.getFieldWidth();

    // PID for Shoot Command autoaim
    public final class HeadingPIDConstants {
        public static final double kP = 10.0;
        public static final double kI = 0.01;
        public static final double kD = 0.5;
        public static final double kMaxAngularVelocity = 8.0;      // rad/s
        public static final double kMaxAngularAcceleration = 10.0;  // rad/s*2
    }

    // PID for teleoperated heading lock
    public final class HeadingLockConstants {
        public static final double kP = 3.5;
        public static final double kI = 0.0;
        public static final double kD = 0.0;
    }

    public final class IntakeConstants {
        public static final int kIntakeMotorID = 2;
        public static final int kPivotMotorID = 2;
        public static final int kCANcoderID = 1;

        // Intake speeds
        public static final double kCollectSpeed = 0.7;
        public static final double kEjectSpeed = -0.7;

        public static final double kIntakeStartTime = 0.25;

        // Pivot positions
        public static final double kStowedPos = 0.80;
        public static final double kSecondRetractPos = 0.50;
        public static final double kFirstRetractPos = 0.24;
        public static final double kIntakePos = 0.1;

        // Motor to CANCoder ratio
        public static final double kMotorToCoderRatio = 37.5;

        // Pivot stall protection
        public static final double kPivotStallCurrentThreshold = 80.0;
        public static final double kPivotInrushDebounceTime = 0.25;
        public static final double kPivotAtTargetTolerance = 0.15;
    }

    public final class TransferConstants {
        public static final int kSpindexerMotorID = 1;
        public static final int kFeederMotorID = 3;

        // Transfer speeds
        public static final double kSpindexerSpeed = 0.8;
        public static final double kFeederSpeed = 1.0;
    }

    public final class ShooterConstants {
        public static final int kLeftMotorID = 4;
        public static final int kRightMotorID = 5;
        public static final int kHoodMotorID = 18;

        // Idle voltage to keep flywheel spinning between shots
        public static final double kIdleVoltage = 2.5;

        // Fixed shooter speeds and angle
        public static final double kCloseShootVoltage = 6.0;
        public static final double kTowerShootVoltage = 6.2;
        public static final double kCloseHoodPos = 0.7;
        public static final double kTowerHoodPos = 0.95;

        // Shooter LUT
        public static final InterpolatingDoubleTreeMap voltageMap 
            = new InterpolatingDoubleTreeMap();

        public static final InterpolatingDoubleTreeMap hoodMap 
            = new InterpolatingDoubleTreeMap();    

        static {
            voltageMap.put(1.0, 8.10);
            voltageMap.put(1.25, 8.15);
            voltageMap.put(1.5, 8.25);
            voltageMap.put(1.75, 8.25);
            voltageMap.put(2.0, 8.25);
            voltageMap.put(2.25, 8.25);
            voltageMap.put(2.5, 8.55);
            voltageMap.put(2.75, 8.55);
            voltageMap.put(3.0, 8.6);
            voltageMap.put(3.25, 8.6);
            voltageMap.put(3.5, 8.65);
            voltageMap.put(3.75, 8.65);
            voltageMap.put(4.0, 8.75);
            voltageMap.put(4.25, 8.75);
            voltageMap.put(4.5, 8.95);
            voltageMap.put(5.0, 9.15);

            hoodMap.put(1.0, 0.70);
            hoodMap.put(1.25, 0.75);
            hoodMap.put(1.5, 0.80);
            hoodMap.put(1.75, 0.90);
            hoodMap.put(2.0, 1.0);
            hoodMap.put(2.25, 1.1);
            hoodMap.put(2.5, 1.2);
            hoodMap.put(2.75, 1.3);
            hoodMap.put(3.0, 1.4);
            hoodMap.put(3.25, 1.5);
            hoodMap.put(3.5, 1.6);
            hoodMap.put(3.75, 1.7);
            hoodMap.put(4.0, 1.8);
            hoodMap.put(4.25, 1.9);
            hoodMap.put(4.5, 2.0);
            hoodMap.put(5.0, 2.1);
        }
    }

    public final class ClimbConstants {
        public static final int kLeftMotorID = 17;
        public static final int kRightMotorID = 10;

        // Climb positions
        public static final double kHomePos = 0;
        public static final double kClimbEndPos = 35;
        public static final double kClimAutoPos = 60;
        public static final double kDeployPos = 78;
    }
}