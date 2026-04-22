package frc.robot.subsystems.shooter;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

/** 4-inch drum shooter driven by two NEO Vortex SparkFlex controllers. */
public class Shooter extends SubsystemBase {
  private final ShooterIO io;
  private final ShooterIOInputsAutoLogged inputs = new ShooterIOInputsAutoLogged();

  private double velocitySetpointRPS = 0.0;

  // Live-tunable setpoint for LUT testing — edit in Elastic/ShuffleBoard under
  // "/Shooter/Tuning/ManualRPS"
  private final LoggedNetworkNumber manualRPS =
      new LoggedNetworkNumber("/Shooter/Tuning/ManualRPS", 30.0);

  public Shooter(ShooterIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Shooter", inputs);

    Logger.recordOutput("Shooter/VelocityRotPerSec", inputs.velocityRotPerSec);
    Logger.recordOutput("Shooter/VelocitySetpointRPS", velocitySetpointRPS);
  }

  /** Run motors at the specified voltage (open-loop). */
  public void runVolts(double volts) {
    velocitySetpointRPS = 0.0;
    io.setVoltage(volts);
  }

  /** Run motors at the specified velocity (rotations per second) using closed-loop PID. */
  public void runVelocity(double rotationsPerSecond) {
    velocitySetpointRPS = rotationsPerSecond;
    io.setVelocity(rotationsPerSecond);
  }

  /**
   * Run motors at the current dashboard-set manual RPS (for LUT tuning). Edit
   * "/Shooter/Tuning/ManualRPS" in Elastic/ShuffleBoard, then call this.
   */
  public void runManualVelocity() {
    runVelocity(manualRPS.get());
  }

  /** Stop the shooter. */
  public void stop() {
    velocitySetpointRPS = 0.0;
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

  public double getVelocity() {
    return inputs.velocityRotPerSec;
  }

  public double getVelocitySetpoint() {
    return velocitySetpointRPS;
  }
}
