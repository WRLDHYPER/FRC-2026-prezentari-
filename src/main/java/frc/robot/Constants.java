package frc.robot;

public final class Constants {
    public static final String kCanBus = "ctre";

    public final class IntakeConstants {
        public static final int kIntakeMotorID = 2;
        public static final int kPivotMotorID = 2;
        public static final int kCANcoderID = 1;

        // Intake speeds
        public static final double kCollectSpeed = 0.75;
        public static final double kEjectSpeed = -0.75;

        // Pivot positions
        public static final double kStowedPos = 0;
        public static final double kIntakePos = 1;

        // Pivot motor (TalonFX) config
        public static final double kP = 1;
        public static final double kI = 0;
        public static final double kD = 0.01;
        
    }
}
