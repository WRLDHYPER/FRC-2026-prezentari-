package frc.robot.subsystems.intake;

import static edu.wpi.first.units.Units.Meters;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import org.ironmaple.simulation.IntakeSimulation;
import org.ironmaple.simulation.IntakeSimulation.IntakeSide;
import org.ironmaple.simulation.drivesims.AbstractDriveTrainSimulation;

/** Physics sim implementation of Intake IO with maple-sim game piece collection. */
public class IntakeIOSim implements IntakeIO {
  private static final DCMotor PIVOT_GEARBOX = DCMotor.getKrakenX60Foc(1);
  private static final DCMotor ROLLER_GEARBOX = DCMotor.getKrakenX60Foc(1);
  private static final double PIVOT_TOTAL_GEAR_RATIO = 75.0; // 37.5 × 2
  private static final double PIVOT_MOI_KG_M2 = 0.002;
  private static final double ROLLER_MOI_KG_M2 = 0.001;
  private static final int MAX_ROBOT_FUEL = 70;

  private final DCMotorSim pivotSim;
  private final DCMotorSim rollerSim;
  private final IntakeSimulation intakeSimulation;

  private final PIDController pivotController = new PIDController(20.0, 0.0, 0.0);
  private boolean pivotClosedLoop = false;
  private double pivotAppliedVolts = 0.0;
  private double rollerAppliedVolts = 0.0;

  /** Tracks fuel held anywhere inside the robot (intake → hopper). Max 60. */
  private int robotFuelCount = 0;

  public IntakeIOSim(AbstractDriveTrainSimulation driveTrainSimulation) {
    pivotSim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(
                PIVOT_GEARBOX, PIVOT_MOI_KG_M2, PIVOT_TOTAL_GEAR_RATIO),
            PIVOT_GEARBOX);
    rollerSim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(ROLLER_GEARBOX, ROLLER_MOI_KG_M2, 2.0),
            ROLLER_GEARBOX);

    intakeSimulation =
        IntakeSimulation.OverTheBumperIntake(
            "Fuel",
            driveTrainSimulation,
            Meters.of(0.64), // intake width
            Meters.of(0.23), // extension length beyond bumper
            IntakeSide.FRONT,
            5 // collect up to 5 fuel per pass from a pile
            );
    intakeSimulation.register();
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    // Extend/retract intake in physics world based on roller state
    if (rollerAppliedVolts > 0.5) {
      intakeSimulation.startIntake();
    } else {
      intakeSimulation.stopIntake();
    }

    if (pivotClosedLoop) {
      double positionRotations = pivotSim.getAngularPositionRotations();
      pivotAppliedVolts = pivotController.calculate(positionRotations);
    }

    pivotSim.setInputVoltage(MathUtil.clamp(pivotAppliedVolts, -12.0, 12.0));
    rollerSim.setInputVoltage(MathUtil.clamp(rollerAppliedVolts, -12.0, 12.0));
    pivotSim.update(0.02);
    rollerSim.update(0.02);

    // Transfer pieces from intake mechanism only when the roller is actively running.
    // Gating on voltage prevents hub-ejected pieces from being silently re-intaked while shooting.
    if (rollerAppliedVolts > 0.5) {
      while (robotFuelCount < MAX_ROBOT_FUEL && intakeSimulation.getGamePiecesAmount() > 0) {
        intakeSimulation.obtainGamePieceFromIntake();
        robotFuelCount++;
      }
    }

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

    inputs.gamePieceCount = robotFuelCount;
    inputs.intakeBufferCount = intakeSimulation.getGamePiecesAmount();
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

  @Override
  public void resetFuelState() {
    robotFuelCount = 0;
    intakeSimulation.setGamePiecesCount(0);
  }

  /** Returns the number of fuel pieces currently held anywhere inside the robot. */
  public int getRobotFuelCount() {
    return robotFuelCount;
  }

  /**
   * Consumes up to {@code count} fuel pieces from the robot's hopper.
   *
   * @return how many pieces were actually consumed
   */
  public int consumeGamePieces(int count) {
    int consumed = Math.min(count, robotFuelCount);
    robotFuelCount -= consumed;
    return consumed;
  }
}
