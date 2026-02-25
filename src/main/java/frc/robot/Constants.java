package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;

public final class Constants {
    public static final String kCanBus = "ctre";
    public static final Translation2d blueHubPose = new Translation2d(0, 0);
    public static final Translation2d redHubPose = new Translation2d(0, 0);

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
            
            hoodMap.put(0.5, 0.1);
        }
    }
}
