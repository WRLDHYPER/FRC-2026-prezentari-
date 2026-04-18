package frc.robot.subsystems.rollerfloor;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.RollerFloorConstants;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

/** Series of interconnected tubes feeding game pieces toward the feeder. */
public class RollerFloor extends SubsystemBase {
  private final RollerFloorIO io;
  private final RollerFloorIOInputsAutoLogged inputs = new RollerFloorIOInputsAutoLogged();

  public RollerFloor(RollerFloorIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("RollerFloor", inputs);
  }

  /** Run the roller floor forward at the configured voltage. */
  public void runForward() {
    io.setVoltage(RollerFloorConstants.FORWARD_VOLTS);
  }

  /** Run the roller floor in reverse at the configured voltage. */
  public void runReverse() {
    io.setVoltage(RollerFloorConstants.REVERSE_VOLTS);
  }

  /** Stop the roller floor. */
  public void stop() {
    io.setVoltage(0.0);
  }

  @AutoLogOutput(key = "RollerFloor/VelocityRotPerSec")
  public double getVelocity() {
    return inputs.velocityRotPerSec;
  }
}
