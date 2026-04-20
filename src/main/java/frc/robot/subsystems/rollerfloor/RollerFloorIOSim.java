package frc.robot.subsystems.rollerfloor;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.constants.RollerFloorConstants;

/** Physics sim implementation of RollerFloor IO. */
public class RollerFloorIOSim implements RollerFloorIO {
  private static final DCMotor GEARBOX = DCMotor.getKrakenX60Foc(1);
  private static final double MOI_KG_M2 = 0.001;

  private final DCMotorSim sim;
  private double appliedVolts = 0.0;

  public RollerFloorIOSim() {
    sim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(GEARBOX, MOI_KG_M2, RollerFloorConstants.GEAR_RATIO),
            GEARBOX);
  }

  @Override
  public void updateInputs(RollerFloorIOInputs inputs) {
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
