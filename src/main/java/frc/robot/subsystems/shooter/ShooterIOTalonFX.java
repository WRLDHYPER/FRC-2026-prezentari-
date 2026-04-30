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
 * Shooter IO for 4 Kraken X60 TalonFX motors. One leader, one same-direction follower, and two
 * reverse followers. All motors run on the RoboRIO CAN bus. PID gains are in ShooterConstants and
 * can be changed there and redeployed.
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
    config.CurrentLimits.SupplyCurrentLimit = ShooterConstants.SUPPLY_CURRENT_LIMIT_AMPS;
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLowerLimit = ShooterConstants.SUPPLY_CURRENT_LOWER_LIMIT_AMPS;
    config.CurrentLimits.SupplyCurrentLowerTime = ShooterConstants.SUPPLY_CURRENT_LOWER_TIME_SECS;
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

    // follower1 is on the same side as the leader, so it spins the same direction
    follower1.setControl(
        new Follower(DeviceConstants.Shooter.LEADER_ID, MotorAlignmentValue.Aligned));
    // follower2 and follower3 are on the opposite side so they need to be inverted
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
    BaseStatusSignal.refreshAll(
        leaderVelocity,
        leaderAppliedVolts,
        leaderCurrent,
        follower1Current,
        follower2Current,
        follower3Current);

    inputs.connected[0] =
        leaderConnectedDebounce.calculate(
            BaseStatusSignal.isAllGood(leaderVelocity, leaderAppliedVolts, leaderCurrent));
    inputs.connected[1] =
        follower1ConnectedDebounce.calculate(BaseStatusSignal.isAllGood(follower1Current));
    inputs.connected[2] =
        follower2ConnectedDebounce.calculate(BaseStatusSignal.isAllGood(follower2Current));
    inputs.connected[3] =
        follower3ConnectedDebounce.calculate(BaseStatusSignal.isAllGood(follower3Current));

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
