package frc.robot.subsystems.shooter;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

/** 4-inch drum shooter driven by four NEO Vortex SparkFlex controllers. VoltageOut only. */
public class Shooter extends SubsystemBase {
  private final ShooterIO io;
  private final ShooterIOInputsAutoLogged inputs = new ShooterIOInputsAutoLogged();

  public Shooter(ShooterIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Shooter", inputs);
  }

  /**
   * Run both flywheel pairs at the specified voltages.
   *
   * @param topVolts voltage for the top pair
   * @param bottomVolts voltage for the bottom pair
   */
  public void runVolts(double topVolts, double bottomVolts) {
    io.setTopVoltage(topVolts);
    io.setBottomVoltage(bottomVolts);
  }

  /** Stop both flywheel pairs. */
  public void stop() {
    io.setTopVoltage(0.0);
    io.setBottomVoltage(0.0);
  }

  @AutoLogOutput(key = "Shooter/TopVelocityRotPerSec")
  public double getTopVelocity() {
    return inputs.topVelocityRotPerSec;
  }

  @AutoLogOutput(key = "Shooter/BottomVelocityRotPerSec")
  public double getBottomVelocity() {
    return inputs.bottomVelocityRotPerSec;
  }
}
