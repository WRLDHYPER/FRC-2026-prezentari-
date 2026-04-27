package frc.robot;

import edu.wpi.first.wpilibj.RobotBase;

/**
 * Entry point for the robot program. Do not add static variables or initialization here. Only
 * change the class passed to startRobot if you rename the main robot class.
 */
public final class Main {
  private Main() {}

  /** Starts the robot. Change the parameter if you rename the main robot class. */
  public static void main(String... args) {
    RobotBase.startRobot(Robot::new);
  }
}
