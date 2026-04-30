package frc.robot.subsystems.feeder;

import static frc.robot.util.PhoenixUtil.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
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
import frc.robot.constants.FeederConstants;

public class FeederIOTalonFX implements FeederIO {
  private final TalonFX leadMotor;
  private final TalonFX followerMotor;

  private final VoltageOut voltageRequest = new VoltageOut(0.0);

  private final StatusSignal<AngularVelocity> leadVelocity;
  private final StatusSignal<Voltage> leadAppliedVolts;
  private final StatusSignal<Current> leadCurrent;
  private final StatusSignal<Current> followerCurrent;

  private final Debouncer leadConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.kFalling);
  private final Debouncer followerConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  public FeederIOTalonFX() {
    leadMotor = new TalonFX(DeviceConstants.Feeder.LEAD_MOTOR_ID, Constants.RIO_BUS);
    followerMotor = new TalonFX(DeviceConstants.Feeder.FOLLOWER_MOTOR_ID, Constants.RIO_BUS);

    TalonFXConfiguration config = new TalonFXConfiguration();
    config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.Feedback.SensorToMechanismRatio = FeederConstants.GEAR_RATIO;
    config.CurrentLimits.StatorCurrentLimit = FeederConstants.STATOR_CURRENT_LIMIT_AMPS;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = FeederConstants.SUPPLY_CURRENT_LIMIT_AMPS;
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    tryUntilOk(5, () -> leadMotor.getConfigurator().apply(config, 0.25));
    tryUntilOk(5, () -> followerMotor.getConfigurator().apply(config, 0.25));

    // Follower mirrors lead in the same direction; set once in constructor
    followerMotor.setControl(
        new Follower(DeviceConstants.Feeder.LEAD_MOTOR_ID, MotorAlignmentValue.Aligned));

    leadVelocity = leadMotor.getVelocity();
    leadAppliedVolts = leadMotor.getMotorVoltage();
    leadCurrent = leadMotor.getStatorCurrent();
    followerCurrent = followerMotor.getStatorCurrent();

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0, leadVelocity, leadAppliedVolts, leadCurrent, followerCurrent);
    leadMotor.optimizeBusUtilization();
    followerMotor.optimizeBusUtilization();
  }

  @Override
  public void updateInputs(FeederIOInputs inputs) {
    BaseStatusSignal.refreshAll(leadVelocity, leadAppliedVolts, leadCurrent, followerCurrent);

    inputs.leadConnected =
        leadConnectedDebounce.calculate(
            BaseStatusSignal.isAllGood(leadVelocity, leadAppliedVolts, leadCurrent));
    inputs.followerConnected =
        followerConnectedDebounce.calculate(BaseStatusSignal.isAllGood(followerCurrent));
    inputs.velocityRotPerSec = leadVelocity.getValueAsDouble();
    inputs.leadAppliedVolts = leadAppliedVolts.getValueAsDouble();
    inputs.leadCurrentAmps = leadCurrent.getValueAsDouble();
    inputs.followerCurrentAmps = followerCurrent.getValueAsDouble();
  }

  @Override
  public void setVoltage(double volts) {
    leadMotor.setControl(voltageRequest.withOutput(volts));
  }
}
