package frc.robot.subsystems.shooter;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

/** Physics sim implementation of Shooter IO. Models all four motors on a single drum shaft. */
public class ShooterIOSim implements ShooterIO {
  private static final double MOI_KG_M2 = 0.003; // flywheel drum moment of inertia

  // All four NEO Vortex motors combined on one shaft, 1:1 gear ratio
  private final DCMotorSim sim;
  private double appliedVolts = 0.0;

  public ShooterIOSim() {
    DCMotor gearbox = DCMotor.getNeoVortex(4);
    sim = new DCMotorSim(LinearSystemId.createDCMotorSystem(gearbox, MOI_KG_M2, 1.0), gearbox);
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    sim.setInputVoltage(MathUtil.clamp(appliedVolts, -12.0, 12.0));
    sim.update(0.02);

    inputs.connected = true;
    inputs.velocityRotPerSec = sim.getAngularVelocityRPM() / 60.0;
    inputs.appliedVolts = appliedVolts;
    inputs.currentAmps = Math.abs(sim.getCurrentDrawAmps());
  }

  @Override
  public void setVoltage(double volts) {
    appliedVolts = volts;
  }
}
