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
 * Shooter IO implementation for two NEO Vortex SparkFlex controllers. ID 53 is the leader; ID 54
 * follows it in the same direction (no inversion).
 */
public class ShooterIOSparkFlex implements ShooterIO {
  private final SparkFlex leader;
  private final SparkFlex follower;

  private final RelativeEncoder encoder;

  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  public ShooterIOSparkFlex() {
    leader = new SparkFlex(DeviceConstants.Shooter.LEADER_MOTOR_ID, MotorType.kBrushless);
    follower = new SparkFlex(DeviceConstants.Shooter.FOLLOWER_MOTOR_ID, MotorType.kBrushless);

    SparkFlexConfig leaderConfig = new SparkFlexConfig();
    leaderConfig.idleMode(IdleMode.kCoast);
    leaderConfig.smartCurrentLimit((int) ShooterConstants.CURRENT_LIMIT_AMPS);
    leader.configure(
        leaderConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);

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
}
