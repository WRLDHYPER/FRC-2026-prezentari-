package frc.robot.subsystems.intake;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.IntakeConstants;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

/** Intake subsystem with a pivoting arm (TalonFX + FusedCANcoder) and a roller (TalonFX). */
public class Intake extends SubsystemBase {

  public enum IntakeState {
    /** Pivot at stowed position, roller stopped. */
    STOWED,
    /** Pivot moving toward deployed position, roller stopped. */
    DEPLOYING,
    /** Pivot at deployed position, roller running to intake game pieces. */
    INTAKING,
    /** Pivot moving back to stowed position, roller stopped. */
    RETRACTING
  }

  private final IntakeIO io;
  private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();
  private IntakeState state = IntakeState.STOWED;

  public Intake(IntakeIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Intake", inputs);

    switch (state) {
      case STOWED:
        io.setPivotPosition(IntakeConstants.PIVOT_STOWED_ROTATIONS);
        io.setRollerVoltage(0.0);
        break;

      case DEPLOYING:
        io.setPivotPosition(IntakeConstants.PIVOT_DEPLOYED_ROTATIONS);
        io.setRollerVoltage(0.0);
        if (isPivotNear(IntakeConstants.PIVOT_DEPLOYED_ROTATIONS)) {
          state = IntakeState.INTAKING;
        }
        break;

      case INTAKING:
        io.setPivotPosition(IntakeConstants.PIVOT_DEPLOYED_ROTATIONS);
        io.setRollerVoltage(IntakeConstants.ROLLER_INTAKE_VOLTS);
        break;

      case RETRACTING:
        io.setPivotPosition(IntakeConstants.PIVOT_STOWED_ROTATIONS);
        io.setRollerVoltage(0.0);
        if (isPivotNear(IntakeConstants.PIVOT_STOWED_ROTATIONS)) {
          state = IntakeState.STOWED;
        }
        break;
    }
  }

  /** Start deploying the intake. No-op if already deployed or deploying. */
  public void deploy() {
    if (state == IntakeState.STOWED) {
      state = IntakeState.DEPLOYING;
    }
  }

  /** Retract the intake to stowed position. */
  public void retract() {
    if (state == IntakeState.DEPLOYING || state == IntakeState.INTAKING) {
      state = IntakeState.RETRACTING;
    }
  }

  /** Run the roller in reverse to eject a game piece. Does not change pivot state. */
  public void eject() {
    io.setRollerVoltage(IntakeConstants.ROLLER_EJECT_VOLTS);
  }

  public IntakeState getState() {
    return state;
  }

  @AutoLogOutput(key = "Intake/PivotPositionRotations")
  public double getPivotPosition() {
    return inputs.pivotPositionRotations;
  }

  @AutoLogOutput(key = "Intake/State")
  public String getStateString() {
    return state.toString();
  }

  private boolean isPivotNear(double targetRotations) {
    return Math.abs(inputs.pivotPositionRotations - targetRotations)
        < IntakeConstants.PIVOT_AT_GOAL_TOLERANCE_ROTATIONS;
  }
}
