package frc.robot.subsystems.intake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

/** Physics sim implementation of Intake IO. */
public class IntakeIOSim implements IntakeIO {
  private static final DCMotor PIVOT_GEARBOX = DCMotor.getKrakenX60Foc(1);
  private static final DCMotor ROLLER_GEARBOX = DCMotor.getKrakenX60Foc(1);
  private static final double PIVOT_TOTAL_GEAR_RATIO = 75.0; // 37.5 × 2
  private static final double PIVOT_MOI_KG_M2 = 0.002;
  private static final double ROLLER_MOI_KG_M2 = 0.001;

  // Sim pivot at full motor-to-axle reduction; position reported in mechanism (axle) rotations
  private final DCMotorSim pivotSim;
  private final DCMotorSim rollerSim;

  private final PIDController pivotController = new PIDController(20.0, 0.0, 0.0);
  private boolean pivotClosedLoop = false;
  private double pivotAppliedVolts = 0.0;
  private double rollerAppliedVolts = 0.0;

  public IntakeIOSim() {
    pivotSim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(
                PIVOT_GEARBOX, PIVOT_MOI_KG_M2, PIVOT_TOTAL_GEAR_RATIO),
            PIVOT_GEARBOX);
    rollerSim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(ROLLER_GEARBOX, ROLLER_MOI_KG_M2, 2.0),
            ROLLER_GEARBOX);
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    // Run position PID if in closed-loop mode
    if (pivotClosedLoop) {
      double positionRotations = pivotSim.getAngularPositionRotations();
      pivotAppliedVolts = pivotController.calculate(positionRotations);
    }

    pivotSim.setInputVoltage(MathUtil.clamp(pivotAppliedVolts, -12.0, 12.0));
    rollerSim.setInputVoltage(MathUtil.clamp(rollerAppliedVolts, -12.0, 12.0));
    pivotSim.update(0.02);
    rollerSim.update(0.02);

    inputs.pivotConnected = true;
    inputs.pivotEncoderConnected = true;
    inputs.pivotPositionRotations = pivotSim.getAngularPositionRotations();
    inputs.pivotVelocityRotPerSec = pivotSim.getAngularVelocityRPM() / 60.0;
    inputs.pivotAppliedVolts = pivotAppliedVolts;
    inputs.pivotCurrentAmps = Math.abs(pivotSim.getCurrentDrawAmps());

    inputs.rollerConnected = true;
    inputs.rollerVelocityRotPerSec = rollerSim.getAngularVelocityRPM() / 60.0;
    inputs.rollerAppliedVolts = rollerAppliedVolts;
    inputs.rollerCurrentAmps = Math.abs(rollerSim.getCurrentDrawAmps());
  }

  @Override
  public void setPivotPosition(double positionRotations) {
    pivotClosedLoop = true;
    pivotController.setSetpoint(positionRotations);
  }

  @Override
  public void setPivotVoltage(double volts) {
    pivotClosedLoop = false;
    pivotAppliedVolts = volts;
  }

  @Override
  public void setRollerVoltage(double volts) {
    rollerAppliedVolts = volts;
  }
}
