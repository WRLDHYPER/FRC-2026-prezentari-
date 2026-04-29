package frc.robot.subsystems.hood;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.constants.HoodConstants;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

/** Hood subsystem, adjusts shot angle via a TalonFX-driven sector gear (3:1). */
public class Hood extends SubsystemBase {

  private final HoodIO io;
  private final HoodIOInputsAutoLogged inputs = new HoodIOInputsAutoLogged();
  private double targetPositionRotations = 0.0;

  // Manual angle setpoint for testing, editable in Elastic/ShuffleBoard under
  // /Hood/Tuning/ManualAngle
  private final LoggedNetworkNumber manualAngle =
      new LoggedNetworkNumber("/Hood/Tuning/ManualAngle", 0.25);

  public Hood(HoodIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Hood", inputs);
  }

  /** Move the hood to the given angle in mechanism rotations. */
  public void setAngle(double rotations) {
    targetPositionRotations = rotations;
    io.setPosition(rotations);
  }

  /** Stop the hood motor (holds position via brake mode). */
  public void stop() {
    io.setVoltage(0.0);
  }

  /**
   * Move the hood to the current dashboard-set manual angle (for LUT tuning). Edit
   * "/Hood/Tuning/ManualAngle" in Elastic/ShuffleBoard, then call this.
   */
  public void setManualAngle() {
    setAngle(manualAngle.get());
  }

  /** Return the hood to the home position (0 rotations) to protect from damage. */
  public void retract() {
    setAngle(0.0);
  }

  @AutoLogOutput(key = "Hood/PositionRotations")
  public double getPosition() {
    return inputs.positionRotations;
  }

  @AutoLogOutput(key = "Hood/AtGoal")
  public boolean atGoal() {
    return Math.abs(inputs.positionRotations - targetPositionRotations)
        < HoodConstants.AT_GOAL_TOLERANCE_ROTATIONS;
  }

  @AutoLogOutput(key = "Hood/GoalPositionRotations")
  public double getGoalPosition() {
    return targetPositionRotations;
  }
}
