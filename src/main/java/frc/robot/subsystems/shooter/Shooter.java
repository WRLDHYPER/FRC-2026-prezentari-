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

  /** Run all four motors at the specified voltage. */
  public void runVolts(double volts) {
    io.setVoltage(volts);
  }

  /** Stop the shooter. */
  public void stop() {
    io.setVoltage(0.0);
  }

  /**
   * Enable or disable projectile firing in simulation. Call with {@code true} only when the robot
   * is aimed and the feeder is actively running; call with {@code false} at all other times so the
   * sim does not launch fuel prematurely or while idling between shots.
   */
  public void setSimFiringEnabled(boolean enabled) {
    io.setFiringEnabled(enabled);
  }

  @AutoLogOutput(key = "Shooter/VelocityRotPerSec")
  public double getVelocity() {
    return inputs.velocityRotPerSec;
  }
}
