package frc.robot.subsystems.feeder;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.constants.FeederConstants;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

/** Series of interconnected tubes feeding game pieces into the shooter. */
public class Feeder extends SubsystemBase {
  private final FeederIO io;
  private final FeederIOInputsAutoLogged inputs = new FeederIOInputsAutoLogged();

  public Feeder(FeederIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Feeder", inputs);
  }

  /** Run the feeder forward at the configured voltage. */
  public void runForward() {
    io.setVoltage(FeederConstants.FORWARD_VOLTS);
  }

  /** Run the feeder in reverse at the configured voltage. */
  public void runReverse() {
    io.setVoltage(FeederConstants.REVERSE_VOLTS);
  }

  /** Stop the feeder. */
  public void stop() {
    io.setVoltage(0.0);
  }

  @AutoLogOutput(key = "Feeder/VelocityRotPerSec")
  public double getVelocity() {
    return inputs.velocityRotPerSec;
  }
}
