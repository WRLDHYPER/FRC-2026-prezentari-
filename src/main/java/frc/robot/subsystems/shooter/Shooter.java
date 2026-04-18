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

  @AutoLogOutput(key = "Shooter/VelocityRotPerSec")
  public double getVelocity() {
    return inputs.velocityRotPerSec;
  }
}
