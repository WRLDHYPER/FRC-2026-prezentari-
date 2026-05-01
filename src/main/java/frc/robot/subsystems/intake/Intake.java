package frc.robot.subsystems.intake;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.constants.IntakeConstants;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

/** Intake subsystem with a pivoting arm (TalonFX + FusedCANcoder) and a roller (TalonFX). */
public class Intake extends SubsystemBase {

  public enum IntakeState {
    /** Pivot at stowed position (0.33 rot), roller stopped. */
    STOWED,
    /** Pivot moving toward deployed position, roller stopped. */
    DEPLOYING,
    /** Pivot at deployed position (0.0 rot), roller running to intake game pieces. */
    INTAKING,
    /** Pivot at deployed position (0.0 rot), roller stopped. */
    DEPLOYED_IDLE,
    /** Pivot moving back to stowed position, roller running to push fuel into feeder. */
    RETRACTING,
    /** Pivot moving to partial stow position (0.16 rot), roller stopped. */
    PARTIAL_STOWING,
    /** Pivot at partial stow position (0.16 rot), roller stopped. */
    PARTIAL_STOWED,
    /**
     * Pivot slowly stepping toward partial stow position at a controlled rate, roller running to
     * feed fuel smoothly. Used during shooting to avoid jamming fuel.
     */
    SLOW_PARTIAL_STOWING,
    /**
     * Pivot oscillates quickly between partial stow and a lower position while the roller runs.
     * Entered automatically after SLOW_PARTIAL_STOWING reaches its target.
     */
    SHOOT_SHAKING
  }

  private final IntakeIO io;
  private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();
  private IntakeState state = IntakeState.STOWED;
  // Tracks the incrementally-stepped target position during SLOW_PARTIAL_STOWING
  private double slowRetractTarget = 0.0;
  // Tracks elapsed time for the SHOOT_SHAKING oscillation
  private final Timer shakeTimer = new Timer();
  // Tracks the current commanded position during SHOOT_SHAKING for logging
  private double currentShakeTarget = 0.0;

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
        io.setRollerVoltage(IntakeConstants.ROLLER_INTAKE_VOLTS);
        if (isPivotNear(IntakeConstants.PIVOT_DEPLOYED_ROTATIONS)) {
          state = IntakeState.INTAKING;
        }
        break;

      case INTAKING:
        io.setPivotPosition(IntakeConstants.PIVOT_DEPLOYED_ROTATIONS);
        io.setRollerVoltage(IntakeConstants.ROLLER_INTAKE_VOLTS);
        break;

      case DEPLOYED_IDLE:
        io.setPivotPosition(IntakeConstants.PIVOT_DEPLOYED_ROTATIONS);
        io.setRollerVoltage(0.0);
        break;

      case RETRACTING:
        io.setPivotPosition(IntakeConstants.PIVOT_STOWED_ROTATIONS);
        io.setRollerVoltage(IntakeConstants.ROLLER_INTAKE_VOLTS);
        if (isPivotNear(IntakeConstants.PIVOT_STOWED_ROTATIONS)) {
          state = IntakeState.STOWED;
        }
        break;

      case PARTIAL_STOWING:
        io.setPivotPosition(IntakeConstants.PIVOT_PARTIAL_STOW_ROTATIONS);
        io.setRollerVoltage(0.0);
        if (isPivotNear(IntakeConstants.PIVOT_PARTIAL_STOW_ROTATIONS)) {
          state = IntakeState.PARTIAL_STOWED;
        }
        break;

      case PARTIAL_STOWED:
        io.setPivotPosition(IntakeConstants.PIVOT_PARTIAL_STOW_ROTATIONS);
        io.setRollerVoltage(0.0);
        break;

      case SLOW_PARTIAL_STOWING:
        io.setRollerVoltage(IntakeConstants.ROLLER_INTAKE_VOLTS);
        slowRetractTarget =
            Math.min(
                slowRetractTarget + IntakeConstants.SLOW_PARTIAL_STOW_RATE_ROT_PER_S * 0.02,
                IntakeConstants.PIVOT_PARTIAL_STOW_ROTATIONS);
        io.setPivotPosition(slowRetractTarget);
        if (isPivotNear(IntakeConstants.PIVOT_PARTIAL_STOW_ROTATIONS)) {
          shakeTimer.restart();
          state = IntakeState.SHOOT_SHAKING;
        }
        break;

      case SHOOT_SHAKING:
        io.setRollerVoltage(IntakeConstants.ROLLER_INTAKE_VOLTS);
        // Oscillate between partial stow (high) and shake-low using a sawtooth on shakeTimer.
        double phase =
            (shakeTimer.get() % IntakeConstants.SHOOT_SHAKE_PERIOD_S)
                / IntakeConstants.SHOOT_SHAKE_PERIOD_S;
        currentShakeTarget =
            phase < 0.5
                ? IntakeConstants.PIVOT_SHOOT_SHAKE_LOW_ROTATIONS
                : IntakeConstants.PIVOT_PARTIAL_STOW_ROTATIONS;
        io.setPivotPositionFast(currentShakeTarget);
        break;
    }
  }

  /**
   * Start deploying the intake and run the roller. If already deployed idle, immediately resumes
   * the roller without re-deploying.
   */
  public void deploy() {
    if (state == IntakeState.STOWED
        || state == IntakeState.PARTIAL_STOWED
        || state == IntakeState.PARTIAL_STOWING
        || state == IntakeState.SLOW_PARTIAL_STOWING
        || state == IntakeState.SHOOT_SHAKING) {
      state = IntakeState.DEPLOYING;
    } else if (state == IntakeState.DEPLOYED_IDLE) {
      state = IntakeState.INTAKING;
    }
  }

  /**
   * Stop the roller while keeping the pivot at the deployed position. No-op if already stowed or
   * retracting.
   */
  public void stopRoller() {
    if (state == IntakeState.DEPLOYING || state == IntakeState.INTAKING) {
      state = IntakeState.DEPLOYED_IDLE;
    }
  }

  /** Retract the intake to fully stowed position. */
  public void retract() {
    if (state == IntakeState.DEPLOYING
        || state == IntakeState.INTAKING
        || state == IntakeState.DEPLOYED_IDLE
        || state == IntakeState.PARTIAL_STOWING
        || state == IntakeState.PARTIAL_STOWED) {
      state = IntakeState.RETRACTING;
    }
  }

  /** Move the intake to the partial stow position (0.16 rot). Stops the roller. */
  public void partialStow() {
    state = IntakeState.PARTIAL_STOWING;
  }

  /**
   * Slowly move the intake toward the partial stow position at a controlled rate. Used during
   * shooting so fuel feeds smoothly without jamming. Initializes the step target from the current
   * position so motion is continuous regardless of where the arm is.
   */
  public void slowPartialStow() {
    if (state != IntakeState.SLOW_PARTIAL_STOWING && state != IntakeState.SHOOT_SHAKING) {
      slowRetractTarget = inputs.pivotPositionRotations;
      state = IntakeState.SLOW_PARTIAL_STOWING;
    }
  }

  /** Run the roller in reverse to eject a game piece. Does not change pivot state. */
  public void eject() {
    io.setRollerVoltage(IntakeConstants.ROLLER_EJECT_VOLTS);
  }

  public IntakeState getState() {
    return state;
  }

  /**
   * Returns true when the intake arm is fully deployed and stable (camera mounted here is usable).
   */
  public boolean isDeployed() {
    return state == IntakeState.INTAKING || state == IntakeState.DEPLOYED_IDLE;
  }

  @AutoLogOutput(key = "Intake/PivotPositionRotations")
  public double getPivotPosition() {
    return inputs.pivotPositionRotations;
  }

  /** Returns the number of fuel pieces held inside the robot (sim only; always 0 on real robot). */
  public int getGamePieceCount() {
    return inputs.gamePieceCount;
  }

  /** Returns pieces in the intake mechanism not yet transferred to the hopper (sim only). */
  public int getIntakeBufferCount() {
    return inputs.intakeBufferCount;
  }

  @AutoLogOutput(key = "Intake/State")
  public String getStateString() {
    return state.toString();
  }

  @AutoLogOutput(key = "Intake/GoalPositionRotations")
  public double getPivotGoal() {
    return switch (state) {
      case STOWED, RETRACTING -> IntakeConstants.PIVOT_STOWED_ROTATIONS;
      case DEPLOYING, INTAKING, DEPLOYED_IDLE -> IntakeConstants.PIVOT_DEPLOYED_ROTATIONS;
      case PARTIAL_STOWING, PARTIAL_STOWED -> IntakeConstants.PIVOT_PARTIAL_STOW_ROTATIONS;
      case SLOW_PARTIAL_STOWING -> slowRetractTarget;
      case SHOOT_SHAKING -> currentShakeTarget;
    };
  }

  private boolean isPivotNear(double targetRotations) {
    return Math.abs(inputs.pivotPositionRotations - targetRotations)
        < IntakeConstants.PIVOT_AT_GOAL_TOLERANCE_ROTATIONS;
  }
}
