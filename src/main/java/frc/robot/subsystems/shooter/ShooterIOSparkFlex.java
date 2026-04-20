package frc.robot.subsystems.shooter;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import edu.wpi.first.math.filter.Debouncer;
import frc.robot.constants.DeviceConstants;
import frc.robot.constants.ShooterConstants;

/**
 * Shooter IO implementation for four NEO Vortex SparkFlex controllers on a single drum shaft.
 * leftLeader is the sole control point; the other three motors follow it. The right-side pair is
 * physically inverted, so their followers use inversion=true.
 */
public class ShooterIOSparkFlex implements ShooterIO {
  private final SparkFlex leftLeader;
  private final SparkFlex leftFollower;
  private final SparkFlex rightLeader;
  private final SparkFlex rightFollower;

  private final RelativeEncoder encoder;

  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  @SuppressWarnings("deprecation")
  public ShooterIOSparkFlex() {
    leftLeader = new SparkFlex(DeviceConstants.Shooter.LEFT_LEADER_MOTOR_ID, MotorType.kBrushless);
    leftFollower =
        new SparkFlex(DeviceConstants.Shooter.LEFT_FOLLOWER_MOTOR_ID, MotorType.kBrushless);
    rightLeader =
        new SparkFlex(DeviceConstants.Shooter.RIGHT_LEADER_MOTOR_ID, MotorType.kBrushless);
    rightFollower =
        new SparkFlex(DeviceConstants.Shooter.RIGHT_FOLLOWER_MOTOR_ID, MotorType.kBrushless);

    SparkFlexConfig leaderConfig = new SparkFlexConfig();
    leaderConfig.idleMode(IdleMode.kCoast);
    leaderConfig.smartCurrentLimit((int) ShooterConstants.CURRENT_LIMIT_AMPS);
    leftLeader.configure(
        leaderConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);

    // Left follower: same side as leader, no inversion
    SparkFlexConfig leftFollowerConfig = new SparkFlexConfig();
    leftFollowerConfig.idleMode(IdleMode.kCoast);
    leftFollowerConfig.smartCurrentLimit((int) ShooterConstants.CURRENT_LIMIT_AMPS);
    leftFollowerConfig.follow(leftLeader, false);
    leftFollower.configure(
        leftFollowerConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);

    // Right-side motors face the opposite direction, so follow with inversion
    SparkFlexConfig rightLeaderConfig = new SparkFlexConfig();
    rightLeaderConfig.idleMode(IdleMode.kCoast);
    rightLeaderConfig.smartCurrentLimit((int) ShooterConstants.CURRENT_LIMIT_AMPS);
    rightLeaderConfig.follow(leftLeader, true);
    rightLeader.configure(
        rightLeaderConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);

    SparkFlexConfig rightFollowerConfig = new SparkFlexConfig();
    rightFollowerConfig.idleMode(IdleMode.kCoast);
    rightFollowerConfig.smartCurrentLimit((int) ShooterConstants.CURRENT_LIMIT_AMPS);
    rightFollowerConfig.follow(leftLeader, true);
    rightFollower.configure(
        rightFollowerConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);

    encoder = leftLeader.getEncoder();
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    inputs.connected =
        connectedDebounce.calculate(leftLeader.getLastError() == com.revrobotics.REVLibError.kOk);
    inputs.velocityRotPerSec = encoder.getVelocity() / 60.0; // convert RPM to rot/s
    inputs.appliedVolts = leftLeader.getAppliedOutput() * leftLeader.getBusVoltage();
    inputs.currentAmps = leftLeader.getOutputCurrent();
  }

  @Override
  public void setVoltage(double volts) {
    leftLeader.setVoltage(volts);
  }
}
