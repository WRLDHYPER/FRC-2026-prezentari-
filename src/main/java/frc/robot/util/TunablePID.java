package frc.robot.util;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class TunablePID {
    private double kP, kI, kD;
    private final String key;

    public TunablePID(String key, double kP, double kI, double kD) {
        this.key = key;
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;

        // Push defaults to dashboard only if not already set
        SmartDashboard.putNumber(key + "/kP", kP);
        SmartDashboard.putNumber(key + "/kI", kI);
        SmartDashboard.putNumber(key + "/kD", kD);
    }

    // Call this in execute() and it will update the controller if values changed
    public void updateController(edu.wpi.first.math.controller.PIDController controller) {
        double newP = SmartDashboard.getNumber(key + "/kP", kP);
        double newI = SmartDashboard.getNumber(key + "/kI", kI);
        double newD = SmartDashboard.getNumber(key + "/kD", kD);

        if (newP != kP || newI != kI || newD != kD) {
            kP = newP;
            kI = newI;
            kD = newD;
            controller.setPID(kP, kI, kD);
        }
    }
}