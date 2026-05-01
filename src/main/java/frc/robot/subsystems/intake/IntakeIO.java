package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.AutoLog;

public interface IntakeIO {
  @AutoLog
  public static class IntakeIOInputs {
    // Pivot motor (TalonFX with FusedCANcoder feedback)
    public boolean pivotConnected = false;
    public boolean pivotEncoderConnected = false;
    // Position in mechanism (pivot axle) rotations, already accounts for full 75:1 reduction
    public double pivotPositionRotations = 0.0;
    public double pivotVelocityRotPerSec = 0.0;
    public double pivotAppliedVolts = 0.0;
    public double pivotCurrentAmps = 0.0;

    // Roller motor (TalonFX)
    public boolean rollerConnected = false;
    public double rollerVelocityRotPerSec = 0.0;
    public double rollerAppliedVolts = 0.0;
    public double rollerCurrentAmps = 0.0;

    // Game pieces held by the intake (simulation only; always 0 on real robot)
    public int gamePieceCount = 0;
    // Pieces contacted by intake mechanism but not yet transferred to robot hopper (sim only)
    public int intakeBufferCount = 0;
  }

  /** Updates the set of loggable inputs. */
  public default void updateInputs(IntakeIOInputs inputs) {}

  /** Run pivot to a position using MotionMagic Slot 0 (mechanism/axle rotations). */
  public default void setPivotPosition(double positionRotations) {}

  /**
   * Run pivot to a position using PositionVoltage Slot 1 — no motion profile, for fast tracking
   * during shake.
   */
  public default void setPivotPositionFast(double positionRotations) {}

  /** Run pivot open loop at the specified voltage. */
  public default void setPivotVoltage(double volts) {}

  /** Run the intake roller at the specified voltage. */
  public default void setRollerVoltage(double volts) {}
}
