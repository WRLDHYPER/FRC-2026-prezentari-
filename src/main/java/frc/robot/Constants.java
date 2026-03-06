package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;

public final class Constants {
    public static final String kCanBus = "ctre";
    public static final Pose2d kBlueHubPose = new Pose2d(4.6, 4.05, new Rotation2d(0));
    public static final Pose2d kRedHubPose = new Pose2d(11.9, 4.05, new Rotation2d(0));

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
        public static final double kStowedPos = 1.80;
        public static final double kSecondRetractPos = 1.79;
        public static final double kFirstRetractPos = 1.4;
        public static final double kIntakePos = 1.1;

        // Motor to CANCoder ratio
        public static final double kMotorToCoderRatio = 37.5;

        // Pivot stall protection
        public static final double kPivotStallCurrentThreshold = 40.0;
        public static final double kPivotInrushDebounceTime = 0.25;
        public static final double kPivotAtTargetTolerance = 1.0;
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

    public final class TransferConstants {
        public static final int kSpindexerMotorID = 1;
        public static final int kFeederMotorID = 3;

        // Transfer speeds
        public static final double kSpindexerSpeed = 0.9;
        public static final double kFeederSpeed = 1.0;
    }

    public final class ShooterConstants {
        public static final int kLeftMotorID = 4;
        public static final int kRightMotorID = 5;
        public static final int kHoodMotorID = 18;

        // Idle voltage to keep flywheel spinning between shots
        public static final double kIdleVoltage = 2.0;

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
            voltageMap.put(1.2, 8.1);
            voltageMap.put(1.3, 8.1);
            voltageMap.put(1.5, 8.2);
            voltageMap.put(1.75, 8.1);
            voltageMap.put(2.0, 8.2);
            voltageMap.put(2.25, 8.2);
            voltageMap.put(2.5, 8.4);
            voltageMap.put(2.75, 8.4);
            voltageMap.put(3.0, 8.4);
            voltageMap.put(3.25, 8.5);
            voltageMap.put(3.5, 8.5);
            voltageMap.put(3.75, 8.5);
            voltageMap.put(4.0, 8.7);
            voltageMap.put(4.25, 8.7);
            voltageMap.put(4.5, 8.9);
            voltageMap.put(5.0, 9.2);

            hoodMap.put(1.2, 0.70);
            hoodMap.put(1.3, 0.75);
            hoodMap.put(1.5, 0.75);
            hoodMap.put(1.75, 0.85);
            hoodMap.put(2.0, 0.90);
            hoodMap.put(2.25, 0.90);
            hoodMap.put(2.5, 0.95);
            hoodMap.put(2.75, 1.1);
            hoodMap.put(3.0, 1.2);
            hoodMap.put(3.25, 1.35);
            hoodMap.put(3.5, 1.5);
            hoodMap.put(3.75, 1.5);
            hoodMap.put(4.0, 1.7);
            hoodMap.put(4.25, 1.7);
            hoodMap.put(4.5, 1.75);
            hoodMap.put(5.0, 1.75);
        }
    }
}