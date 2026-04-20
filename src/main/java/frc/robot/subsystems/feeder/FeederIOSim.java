package frc.robot.subsystems.feeder;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.constants.FeederConstants;

/** Physics sim implementation of Feeder IO. Models the lead motor only. */
public class FeederIOSim implements FeederIO {
  private static final DCMotor GEARBOX = DCMotor.getKrakenX60Foc(1);
  private static final double MOI_KG_M2 = 0.001;

  private final DCMotorSim sim;
  private double appliedVolts = 0.0;

  public FeederIOSim() {
    sim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(GEARBOX, MOI_KG_M2, FeederConstants.GEAR_RATIO),
            GEARBOX);
  }

  @Override
  public void updateInputs(FeederIOInputs inputs) {
    sim.setInputVoltage(MathUtil.clamp(appliedVolts, -12.0, 12.0));
    sim.update(0.02);

    inputs.leadConnected = true;
    inputs.followerConnected = true;
    inputs.velocityRotPerSec = sim.getAngularVelocityRPM() / 60.0;
    inputs.leadAppliedVolts = appliedVolts;
    inputs.leadCurrentAmps = Math.abs(sim.getCurrentDrawAmps());
    inputs.followerCurrentAmps = Math.abs(sim.getCurrentDrawAmps());
  }

  @Override
  public void setVoltage(double volts) {
    appliedVolts = volts;
  }
}
