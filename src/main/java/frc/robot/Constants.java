package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;

public final class Constants {
    public static final String kCanBus = "ctre";
    public static final Pose2d kBlueHubPose = new Pose2d(4.625, 4.115, new Rotation2d(0));
    public static final Pose2d kRedHubPose = new Pose2d(11.975, 4.115, new Rotation2d(0));

    public final class ShootCommandConstants {
        public static final double kHeadingkP = 5.0;
        public static final double kHeadingkI = 0.0;
        public static final double kHeadingkD = 0.0;
    }

    public final class IntakeConstants {
        public static final int kIntakeMotorID = 2;
        public static final int kPivotMotorID = 2;
        public static final int kCANcoderID = 1;

        // Intake speeds
        public static final double kCollectSpeed = 0.75;
        public static final double kEjectSpeed = -0.75;

        // Pivot positions
        public static final double kStowedPos = 0.7;
        public static final double kIntakePos = 0;
        public static final double kShakePos = 0.2;
    }

    public final class ClimbConstants {
        public static final int kLeftMotorID = 17;
        public static final int kRightMotorID = 10;

        // Climb positions
        public static final double kHomePos = 0;
        public static final double kClimbPos = 0.5;
        public static final double kExtendPos = 1;
    }

    public final class TransferConstants {
        public static final int kSpindexerMotorID = 1;
        public static final int kFeederMotorID = 3;

        // Transfer speeds
        public static final double kSpindexerSpeed = 0.60;
        public static final double kFeederSpeed = 1;
    }

    public final class ShooterConstants {
        public static final int kLeftMotorID = 4;
        public static final int kRightMotorID = 5;
        public static final int kHoodMotorID = 18;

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
            voltageMap.put(1.0, 6.0);
            voltageMap.put(1.25, 6.0);
            voltageMap.put(1.5, 6.1);
            voltageMap.put(1.75, 6.1);
            voltageMap.put(2.0, 6.2);
            voltageMap.put(2.25, 6.2);
            voltageMap.put(2.5, 6.35);
            voltageMap.put(2.75, 6.35);
            voltageMap.put(3.0, 6.4);
            voltageMap.put(3.5, 6.55);
            voltageMap.put(4.0, 6.7);
            voltageMap.put(4.5, 6.9);
            voltageMap.put(5.0, 7.2);
            voltageMap.put(5.5, 7.4);
            voltageMap.put(6.0, 7.6);

            hoodMap.put(1.0, 0.7);
            hoodMap.put(1.25, 0.85);
            hoodMap.put(1.5, 0.9);
            hoodMap.put(1.75, 0.95);
            hoodMap.put(2.0, 0.95);
            hoodMap.put(2.25, 1.0);
            hoodMap.put(2.5, 1.12);
            hoodMap.put(2.75, 1.25);
            hoodMap.put(3.0, 1.35);
            hoodMap.put(3.5, 1.55);
            hoodMap.put(4.0, 1.75);
            hoodMap.put(4.5, 1.8);
            hoodMap.put(5.0, 1.8);
            hoodMap.put(5.5, 1.85);
            hoodMap.put(6.0, 1.95);
        }
    }
}
