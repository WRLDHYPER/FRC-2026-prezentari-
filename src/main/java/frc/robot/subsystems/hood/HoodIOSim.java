package frc.robot.subsystems.hood;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.constants.HoodConstants;

/** Physics sim implementation of Hood IO. */
public class HoodIOSim implements HoodIO {
  private static final DCMotor GEARBOX = DCMotor.getKrakenX44(1);
  private static final double MOI_KG_M2 = 0.001; // TODO: refine with CAD

  private final DCMotorSim sim;
  private final PIDController controller = new PIDController(20.0, 0.0, 0.0);
  private boolean closedLoop = false;
  private double appliedVolts = 0.0;

  public HoodIOSim() {
    sim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(GEARBOX, MOI_KG_M2, HoodConstants.TOTAL_GEAR_RATIO),
            GEARBOX); // TOTAL_GEAR_RATIO = 3.0
  }

  @Override
  public void updateInputs(HoodIOInputs inputs) {
    if (closedLoop) {
      appliedVolts = controller.calculate(sim.getAngularPositionRotations());
    }

    sim.setInputVoltage(MathUtil.clamp(appliedVolts, -12.0, 12.0));
    sim.update(0.02);

    inputs.connected = true;
    inputs.positionRotations = sim.getAngularPositionRotations();
    inputs.velocityRotPerSec = sim.getAngularVelocityRPM() / 60.0;
    inputs.appliedVolts = appliedVolts;
    inputs.currentAmps = Math.abs(sim.getCurrentDrawAmps());
  }

  @Override
  public void setPosition(double positionRotations) {
    closedLoop = true;
    controller.setSetpoint(positionRotations);
  }

  @Override
  public void setVoltage(double volts) {
    closedLoop = false;
    appliedVolts = volts;
  }
}
