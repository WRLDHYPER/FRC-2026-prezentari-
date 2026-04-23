package frc.robot.subsystems.shooter;

import static frc.robot.util.PhoenixUtil.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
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
 * Shooter IO implementation for 4× Kraken X60 TalonFX motors. One leader, one same-direction
 * follower, and two opposite-direction followers. All motors are on the RoboRIO CAN bus. Velocity
 * closed-loop uses FOC (slot 0); PID gains are configured in code from {@link ShooterConstants} and
 * can be adjusted there then redeployed.
 */
public class ShooterIOTalonFX implements ShooterIO {
  private final TalonFX leader;
  private final TalonFX follower1;
  private final TalonFX follower2;
  private final TalonFX follower3;

  private final VelocityVoltage velocityRequest =
      new VelocityVoltage(0.0).withSlot(0).withEnableFOC(true);
  private final VoltageOut voltageRequest = new VoltageOut(0.0);

  private final StatusSignal<AngularVelocity> leaderVelocity;
  private final StatusSignal<Voltage> leaderAppliedVolts;
  private final StatusSignal<Current> leaderCurrent;
  private final StatusSignal<Current> follower1Current;
  private final StatusSignal<Current> follower2Current;
  private final StatusSignal<Current> follower3Current;

  private final Debouncer leaderConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.kFalling);
  private final Debouncer follower1ConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.kFalling);
  private final Debouncer follower2ConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.kFalling);
  private final Debouncer follower3ConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  public ShooterIOTalonFX() {
    leader = new TalonFX(DeviceConstants.Shooter.LEADER_ID, Constants.RIO_BUS);
    follower1 = new TalonFX(DeviceConstants.Shooter.FOLLOWER_1_ID, Constants.RIO_BUS);
    follower2 = new TalonFX(DeviceConstants.Shooter.FOLLOWER_2_ID, Constants.RIO_BUS);
    follower3 = new TalonFX(DeviceConstants.Shooter.FOLLOWER_3_ID, Constants.RIO_BUS);

    TalonFXConfiguration config = new TalonFXConfiguration();
    config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    config.CurrentLimits.StatorCurrentLimit = ShooterConstants.STATOR_CURRENT_LIMIT_AMPS;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.Slot0.kP = ShooterConstants.VELOCITY_KP;
    config.Slot0.kI = ShooterConstants.VELOCITY_KI;
    config.Slot0.kD = ShooterConstants.VELOCITY_KD;
    config.Slot0.kS = ShooterConstants.VELOCITY_KS;
    config.Slot0.kV = ShooterConstants.VELOCITY_KV;
    config.Slot0.kA = ShooterConstants.VELOCITY_KA;

    tryUntilOk(5, () -> leader.getConfigurator().apply(config, 0.25));
    tryUntilOk(5, () -> follower1.getConfigurator().apply(config, 0.25));
    tryUntilOk(5, () -> follower2.getConfigurator().apply(config, 0.25));
    tryUntilOk(5, () -> follower3.getConfigurator().apply(config, 0.25));

    // follower1: same side as leader — spins in the same direction
    follower1.setControl(
        new Follower(DeviceConstants.Shooter.LEADER_ID, MotorAlignmentValue.Aligned));
    // follower2 & follower3: opposite side — physically reversed, so invert output
    follower2.setControl(
        new Follower(DeviceConstants.Shooter.LEADER_ID, MotorAlignmentValue.Opposed));
    follower3.setControl(
        new Follower(DeviceConstants.Shooter.LEADER_ID, MotorAlignmentValue.Opposed));

    leaderVelocity = leader.getVelocity();
    leaderAppliedVolts = leader.getMotorVoltage();
    leaderCurrent = leader.getStatorCurrent();
    follower1Current = follower1.getStatorCurrent();
    follower2Current = follower2.getStatorCurrent();
    follower3Current = follower3.getStatorCurrent();

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0,
        leaderVelocity,
        leaderAppliedVolts,
        leaderCurrent,
        follower1Current,
        follower2Current,
        follower3Current);
    leader.optimizeBusUtilization();
    follower1.optimizeBusUtilization();
    follower2.optimizeBusUtilization();
    follower3.optimizeBusUtilization();
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    var leaderStatus =
        BaseStatusSignal.refreshAll(leaderVelocity, leaderAppliedVolts, leaderCurrent);
    var f1Status = BaseStatusSignal.refreshAll(follower1Current);
    var f2Status = BaseStatusSignal.refreshAll(follower2Current);
    var f3Status = BaseStatusSignal.refreshAll(follower3Current);

    inputs.connected[0] = leaderConnectedDebounce.calculate(leaderStatus.isOK());
    inputs.connected[1] = follower1ConnectedDebounce.calculate(f1Status.isOK());
    inputs.connected[2] = follower2ConnectedDebounce.calculate(f2Status.isOK());
    inputs.connected[3] = follower3ConnectedDebounce.calculate(f3Status.isOK());

    inputs.velocityRotPerSec = leaderVelocity.getValueAsDouble();
    inputs.appliedVolts = leaderAppliedVolts.getValueAsDouble();
    inputs.currentAmps[0] = leaderCurrent.getValueAsDouble();
    inputs.currentAmps[1] = follower1Current.getValueAsDouble();
    inputs.currentAmps[2] = follower2Current.getValueAsDouble();
    inputs.currentAmps[3] = follower3Current.getValueAsDouble();
  }

  @Override
  public void setVelocity(double rotationsPerSecond) {
    leader.setControl(velocityRequest.withVelocity(rotationsPerSecond));
  }

  @Override
  public void setVoltage(double volts) {
    leader.setControl(voltageRequest.withOutput(volts));
  }
}
