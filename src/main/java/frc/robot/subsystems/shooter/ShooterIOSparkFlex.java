package frc.robot.subsystems.shooter;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import edu.wpi.first.math.filter.Debouncer;
import frc.robot.constants.DeviceConstants;
import frc.robot.constants.ShooterConstants;

/**
 * Shooter IO implementation for two NEO Vortex SparkFlex controllers. ID 53 is the leader; ID 54
 * follows it in the same direction (no inversion).
 */
public class ShooterIOSparkFlex implements ShooterIO {
  private final SparkFlex leader;
  private final SparkFlex follower;

  private final RelativeEncoder encoder;
  private final SparkClosedLoopController closedLoopController;

  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  public ShooterIOSparkFlex() {
    leader = new SparkFlex(DeviceConstants.Shooter.LEADER_MOTOR_ID, MotorType.kBrushless);
    follower = new SparkFlex(DeviceConstants.Shooter.FOLLOWER_MOTOR_ID, MotorType.kBrushless);

    SparkFlexConfig leaderConfig = new SparkFlexConfig();
    leaderConfig.idleMode(IdleMode.kCoast);
    leaderConfig.smartCurrentLimit((int) ShooterConstants.CURRENT_LIMIT_AMPS);
    // NEO Vortex uses a UVW (hall-effect) encoder. The default filter is period=32ms, depth=8
    // giving a 256ms velocity measurement window (~128ms phase lag) — too slow for flywheel PID.
    // Reduce to period=8ms (minimum), depth=2 → 16ms window (~8ms lag), a 16× improvement.
    // See: https://www.chiefdelphi.com/t/514567
    leaderConfig
        .encoder
        .uvwMeasurementPeriod(ShooterConstants.VELOCITY_MEASUREMENT_PERIOD_MS)
        .uvwAverageDepth(ShooterConstants.VELOCITY_AVERAGE_DEPTH);
    // closedLoop is a public field on SparkBaseConfig (not a method call)
    leaderConfig.closedLoop.pid(
        ShooterConstants.VELOCITY_KP, ShooterConstants.VELOCITY_KI, ShooterConstants.VELOCITY_KD);
    // feedForward.kV is in V/RPM (12 V at free speed provides the baseline feedforward)
    leaderConfig.closedLoop.feedForward.kV(ShooterConstants.VELOCITY_KV);
    leader.configure(
        leaderConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);

    closedLoopController = leader.getClosedLoopController();

    SparkFlexConfig followerConfig = new SparkFlexConfig();
    followerConfig.idleMode(IdleMode.kCoast);
    followerConfig.smartCurrentLimit((int) ShooterConstants.CURRENT_LIMIT_AMPS);
    followerConfig.follow(leader, true);
    follower.configure(
        followerConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);

    encoder = leader.getEncoder();
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    inputs.connected =
        connectedDebounce.calculate(leader.getLastError() == com.revrobotics.REVLibError.kOk);
    inputs.velocityRotPerSec = encoder.getVelocity() / 60.0; // convert RPM to rot/s
    inputs.appliedVolts = leader.getAppliedOutput() * leader.getBusVoltage();
    inputs.currentAmps = leader.getOutputCurrent();
  }

  @Override
  public void setVoltage(double volts) {
    leader.setVoltage(volts);
  }

  @Override
  public void setVelocity(double rotationsPerSecond) {
    // REVLib encoder reports in RPM; convert RPS → RPM for the setpoint
    closedLoopController.setSetpoint(rotationsPerSecond * 60.0, ControlType.kVelocity);
  }

  @Override
  public void setPID(double kP, double kI, double kD, double kV) {
    // Build a partial config with only the closed-loop gains and apply without resetting other
    // settings (encoder filter, idle mode, etc.) and without persisting to flash.
    SparkFlexConfig config = new SparkFlexConfig();
    config.closedLoop.pid(kP, kI, kD);
    config.closedLoop.feedForward.kV(kV);
    leader.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
  }
}
