package frc.robot.util;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.ProfiledPIDController;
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

    // Overload for standard PIDController
    public void updateController(PIDController controller) {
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

    // Overload for ProfiledPIDController
    public void updateController(ProfiledPIDController controller) {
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