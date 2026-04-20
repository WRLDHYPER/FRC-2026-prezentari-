package frc.robot.subsystems.shooter;

import static frc.robot.util.PhoenixUtil.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.constants.Constants;
import frc.robot.constants.DeviceConstants;
import frc.robot.constants.ShooterConstants;

/**
 * Shooter IO implementation for four Kraken X60 TalonFX controllers on a single drum shaft.
 * leftLeader is the sole control point; the other three motors follow it. The right-side pair is
 * physically inverted, so their followers use MotorAlignmentValue.Opposed.
 */
public class ShooterIOTalonFX implements ShooterIO {
  private final TalonFX leftLeader;
  private final TalonFX leftFollower;
  private final TalonFX rightLeader;
  private final TalonFX rightFollower;

  private final VoltageOut voltageRequest = new VoltageOut(0.0);

  private final StatusSignal<AngularVelocity> velocity;
  private final StatusSignal<Voltage> appliedVolts;
  private final StatusSignal<Current> current;

  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  public ShooterIOTalonFX() {
    leftLeader = new TalonFX(DeviceConstants.Shooter.LEFT_LEADER_MOTOR_ID, Constants.RIO_BUS);
    leftFollower = new TalonFX(DeviceConstants.Shooter.LEFT_FOLLOWER_MOTOR_ID, Constants.RIO_BUS);
    rightLeader = new TalonFX(DeviceConstants.Shooter.RIGHT_LEADER_MOTOR_ID, Constants.RIO_BUS);
    rightFollower = new TalonFX(DeviceConstants.Shooter.RIGHT_FOLLOWER_MOTOR_ID, Constants.RIO_BUS);

    TalonFXConfiguration config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    config.CurrentLimits.StatorCurrentLimit = ShooterConstants.CURRENT_LIMIT_AMPS;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    tryUntilOk(5, () -> leftLeader.getConfigurator().apply(config, 0.25));
    tryUntilOk(5, () -> leftFollower.getConfigurator().apply(config, 0.25));
    tryUntilOk(5, () -> rightLeader.getConfigurator().apply(config, 0.25));
    tryUntilOk(5, () -> rightFollower.getConfigurator().apply(config, 0.25));

    // Left follower: same side as leader, same direction
    leftFollower.setControl(
        new Follower(DeviceConstants.Shooter.LEFT_LEADER_MOTOR_ID, MotorAlignmentValue.Aligned));
    // Right-side motors face the opposite direction physically, so oppose the leader
    rightLeader.setControl(
        new Follower(DeviceConstants.Shooter.LEFT_LEADER_MOTOR_ID, MotorAlignmentValue.Opposed));
    rightFollower.setControl(
        new Follower(DeviceConstants.Shooter.LEFT_LEADER_MOTOR_ID, MotorAlignmentValue.Opposed));

    velocity = leftLeader.getVelocity();
    appliedVolts = leftLeader.getMotorVoltage();
    current = leftLeader.getStatorCurrent();

    BaseStatusSignal.setUpdateFrequencyForAll(50.0, velocity, appliedVolts, current);
    leftLeader.optimizeBusUtilization();
    leftFollower.optimizeBusUtilization();
    rightLeader.optimizeBusUtilization();
    rightFollower.optimizeBusUtilization();
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    var status = BaseStatusSignal.refreshAll(velocity, appliedVolts, current);
    inputs.connected = connectedDebounce.calculate(status.isOK());
    inputs.velocityRotPerSec = velocity.getValueAsDouble();
    inputs.appliedVolts = appliedVolts.getValueAsDouble();
    inputs.currentAmps = current.getValueAsDouble();
  }

  @Override
  public void setVoltage(double volts) {
    leftLeader.setControl(voltageRequest.withOutput(volts));
  }
}
