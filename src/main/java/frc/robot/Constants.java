package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;

public final class Constants {
    public static final String kCanBus = "ctre";
    public static final Pose2d blueHubPose = new Pose2d(4.625, 4, new Rotation2d(0));
    public static final Pose2d redHubPose = new Pose2d(11.915, 4, new Rotation2d(0));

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
        public static final double kCollectSpeed = 1;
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
        public static final double kSpindexerSpeed = 0.75;
        public static final double kFeederSpeed = 1;
    }

    public final class ShooterConstants {
        public static final int kLeftMotorID = 4;
        public static final int kRightMotorID = 5;
        public static final int kHoodMotorID = 18;

        // Fixed shooter speeds and angle
        public static final double kCloseShootSpd = 0.5;
        public static final double kTowerShootSpd = 0.5;
        public static final double kCloseHoodPos = 0.1;
        public static final double kTowerHoodPos = 0.1;

        // Shooter LUT
        public static final InterpolatingDoubleTreeMap velocityMap 
            = new InterpolatingDoubleTreeMap();

        public static final InterpolatingDoubleTreeMap hoodMap 
            = new InterpolatingDoubleTreeMap();    

        static {
            velocityMap.put(0.5, 3000.0);
            velocityMap.put(0.75, 3500.0);
            velocityMap.put(1.0, 4000.0);
            velocityMap.put(1.25, 4250.0);
            velocityMap.put(1.5, 5000.0);
            velocityMap.put(2.0, 5250.0);
            velocityMap.put(2.5, 5400.0);

            hoodMap.put(0.5, 0.1);
            hoodMap.put(1.0, 0.2);
            hoodMap.put(1.5, 0.25);
            hoodMap.put(2.0, 0.3);
            hoodMap.put(2.5, 0.4);
            hoodMap.put(3.0, 0.5);
        }
    }
}
