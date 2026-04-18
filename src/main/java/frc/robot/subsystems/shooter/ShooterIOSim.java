package frc.robot.subsystems.shooter;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

/** Physics sim implementation of Shooter IO. Models each pair as two combined NEO Vortex motors. */
public class ShooterIOSim implements ShooterIO {
  private static final double MOI_KG_M2 = 0.003; // flywheel drum moment of inertia

  // Two motors combined per pair (2× NEO Vortex), 1:1 gear ratio
  private final DCMotorSim topSim;
  private final DCMotorSim bottomSim;

  private double topAppliedVolts = 0.0;
  private double bottomAppliedVolts = 0.0;

  public ShooterIOSim() {
    DCMotor pairGearbox = DCMotor.getNeoVortex(2);
    topSim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(pairGearbox, MOI_KG_M2, 1.0), pairGearbox);
    bottomSim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(pairGearbox, MOI_KG_M2, 1.0), pairGearbox);
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    topSim.setInputVoltage(MathUtil.clamp(topAppliedVolts, -12.0, 12.0));
    bottomSim.setInputVoltage(MathUtil.clamp(bottomAppliedVolts, -12.0, 12.0));
    topSim.update(0.02);
    bottomSim.update(0.02);

    inputs.topConnected = true;
    inputs.topVelocityRotPerSec = topSim.getAngularVelocityRPM() / 60.0;
    inputs.topAppliedVolts = topAppliedVolts;
    inputs.topCurrentAmps = Math.abs(topSim.getCurrentDrawAmps());

    inputs.bottomConnected = true;
    inputs.bottomVelocityRotPerSec = bottomSim.getAngularVelocityRPM() / 60.0;
    inputs.bottomAppliedVolts = bottomAppliedVolts;
    inputs.bottomCurrentAmps = Math.abs(bottomSim.getCurrentDrawAmps());
  }

  @Override
  public void setTopVoltage(double volts) {
    topAppliedVolts = volts;
  }

  @Override
  public void setBottomVoltage(double volts) {
    bottomAppliedVolts = volts;
  }
}
