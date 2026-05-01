package frc.robot.subsystems.intake;

import static frc.robot.util.PhoenixUtil.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.constants.Constants;
import frc.robot.constants.DeviceConstants;
import frc.robot.constants.IntakeConstants;

/**
 * Intake IO implementation for a TalonFX pivot motor with FusedCANcoder feedback and two TalonFX
 * roller motors. The pivot motor and CANcoder are on the CANivore bus; roller motors are on the
 * RoboRIO bus.
 */
public class IntakeIOTalonFX implements IntakeIO {
  private final TalonFX pivotMotor;
  private final TalonFX rollerMotor;
  private final TalonFX rollerFollowerMotor;
  private final CANcoder pivotEncoder;

  // Pivot control requests
  private final MotionMagicVoltage motionMagicRequest = new MotionMagicVoltage(0.0).withSlot(0);
  private final PositionVoltage positionRequest = new PositionVoltage(0.0).withSlot(1);
  private final VoltageOut pivotVoltageRequest = new VoltageOut(0.0);

  // Roller control
  private final VoltageOut rollerVoltageRequest = new VoltageOut(0.0);

  // Pivot status signals
  private final StatusSignal<Angle> pivotPosition;
  private final StatusSignal<AngularVelocity> pivotVelocity;
  private final StatusSignal<Voltage> pivotAppliedVolts;
  private final StatusSignal<Current> pivotCurrent;
  private final StatusSignal<Angle> encoderAbsPosition;

  // Roller status signals
  private final StatusSignal<AngularVelocity> rollerVelocity;
  private final StatusSignal<Voltage> rollerAppliedVolts;
  private final StatusSignal<Current> rollerCurrent;

  // Connection debouncers
  private final Debouncer pivotConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.kFalling);
  private final Debouncer encoderConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.kFalling);
  private final Debouncer rollerConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  public IntakeIOTalonFX() {
    pivotMotor = new TalonFX(DeviceConstants.Intake.PIVOT_MOTOR_ID, Constants.CANIVORE_BUS);
    rollerMotor = new TalonFX(DeviceConstants.Intake.ROLLER_MOTOR_ID, Constants.RIO_BUS);
    rollerFollowerMotor =
        new TalonFX(DeviceConstants.Intake.ROLLER_FOLLOWER_MOTOR_ID, Constants.RIO_BUS);
    pivotEncoder = new CANcoder(DeviceConstants.Intake.PIVOT_CANCODER_ID, Constants.CANIVORE_BUS);

    // Configure CANcoder
    CANcoderConfiguration encoderConfig = new CANcoderConfiguration();
    encoderConfig.MagnetSensor.MagnetOffset = IntakeConstants.CANCODER_OFFSET_ROTATIONS;
    encoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue.Clockwise_Positive;
    encoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 1;
    tryUntilOk(5, () -> pivotEncoder.getConfigurator().apply(encoderConfig, 0.25));

    // Configure pivot motor with FusedCANcoder feedback
    TalonFXConfiguration pivotConfig = new TalonFXConfiguration();
    pivotConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    pivotConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    pivotConfig.Feedback.FeedbackRemoteSensorID = DeviceConstants.Intake.PIVOT_CANCODER_ID;
    pivotConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
    // 37.5:1 from motor to CANcoder, then 2:1 from CANcoder to pivot axle
    // With both ratios set, the TalonFX reports position in pivot axle rotations
    pivotConfig.Feedback.RotorToSensorRatio = IntakeConstants.ROTOR_TO_SENSOR_RATIO;
    pivotConfig.Feedback.SensorToMechanismRatio = IntakeConstants.SENSOR_TO_MECHANISM_RATIO;
    pivotConfig.Slot0.kP = IntakeConstants.PIVOT_KP;
    pivotConfig.Slot0.kI = IntakeConstants.PIVOT_KI;
    pivotConfig.Slot0.kD = IntakeConstants.PIVOT_KD;
    pivotConfig.Slot0.kS = IntakeConstants.PIVOT_KS;
    pivotConfig.Slot0.kV = IntakeConstants.PIVOT_KV;
    pivotConfig.Slot0.kA = IntakeConstants.PIVOT_KA;
    pivotConfig.Slot0.kG = IntakeConstants.PIVOT_KG;
    pivotConfig.Slot0.GravityType = GravityTypeValue.Arm_Cosine;
    pivotConfig.Slot1.kP = IntakeConstants.SHAKE_KP;
    pivotConfig.Slot1.kI = IntakeConstants.SHAKE_KI;
    pivotConfig.Slot1.kD = IntakeConstants.SHAKE_KD;
    pivotConfig.Slot1.kS = IntakeConstants.SHAKE_KS;
    pivotConfig.Slot1.kV = IntakeConstants.SHAKE_KV;
    pivotConfig.Slot1.kA = IntakeConstants.SHAKE_KA;
    pivotConfig.Slot1.kG = IntakeConstants.SHAKE_KG;
    pivotConfig.Slot1.GravityType = GravityTypeValue.Arm_Cosine;
    pivotConfig.MotionMagic.MotionMagicCruiseVelocity =
        IntakeConstants.MOTION_MAGIC_CRUISE_VELOCITY;
    pivotConfig.MotionMagic.MotionMagicAcceleration = IntakeConstants.MOTION_MAGIC_ACCELERATION;
    pivotConfig.CurrentLimits.StatorCurrentLimit = IntakeConstants.PIVOT_STATOR_CURRENT_LIMIT_AMPS;
    pivotConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    pivotConfig.CurrentLimits.SupplyCurrentLimit = IntakeConstants.PIVOT_SUPPLY_CURRENT_LIMIT_AMPS;
    pivotConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    tryUntilOk(5, () -> pivotMotor.getConfigurator().apply(pivotConfig, 0.25));

    // Configure roller motor
    TalonFXConfiguration rollerConfig = new TalonFXConfiguration();
    rollerConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    // 1:2 reduction on the roller
    rollerConfig.Feedback.SensorToMechanismRatio = IntakeConstants.ROLLER_GEAR_RATIO;
    rollerConfig.CurrentLimits.StatorCurrentLimit =
        IntakeConstants.ROLLER_STATOR_CURRENT_LIMIT_AMPS;
    rollerConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    rollerConfig.CurrentLimits.SupplyCurrentLimit =
        IntakeConstants.ROLLER_SUPPLY_CURRENT_LIMIT_AMPS;
    rollerConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    tryUntilOk(5, () -> rollerMotor.getConfigurator().apply(rollerConfig, 0.25));
    tryUntilOk(5, () -> rollerFollowerMotor.getConfigurator().apply(rollerConfig, 0.25));
    rollerFollowerMotor.setControl(
        new Follower(DeviceConstants.Intake.ROLLER_MOTOR_ID, MotorAlignmentValue.Opposed));

    // Assign and configure status signals
    pivotPosition = pivotMotor.getPosition();
    pivotVelocity = pivotMotor.getVelocity();
    pivotAppliedVolts = pivotMotor.getMotorVoltage();
    pivotCurrent = pivotMotor.getStatorCurrent();
    encoderAbsPosition = pivotEncoder.getAbsolutePosition();

    rollerVelocity = rollerMotor.getVelocity();
    rollerAppliedVolts = rollerMotor.getMotorVoltage();
    rollerCurrent = rollerMotor.getStatorCurrent();

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0,
        pivotPosition,
        pivotVelocity,
        pivotAppliedVolts,
        pivotCurrent,
        encoderAbsPosition,
        rollerVelocity,
        rollerAppliedVolts,
        rollerCurrent);
    pivotMotor.optimizeBusUtilization();
    rollerMotor.optimizeBusUtilization();
    rollerFollowerMotor.optimizeBusUtilization();
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    inputs.pivotConnected =
        pivotConnectedDebounce.calculate(
            BaseStatusSignal.isAllGood(
                pivotPosition, pivotVelocity, pivotAppliedVolts, pivotCurrent));
    inputs.pivotEncoderConnected =
        encoderConnectedDebounce.calculate(BaseStatusSignal.isAllGood(encoderAbsPosition));
    // Position is already in pivot axle rotations due to the gear ratio config above
    inputs.pivotPositionRotations = pivotPosition.getValueAsDouble();
    inputs.pivotVelocityRotPerSec = pivotVelocity.getValueAsDouble();
    inputs.pivotAppliedVolts = pivotAppliedVolts.getValueAsDouble();
    inputs.pivotCurrentAmps = pivotCurrent.getValueAsDouble();

    inputs.rollerConnected =
        rollerConnectedDebounce.calculate(
            BaseStatusSignal.isAllGood(rollerVelocity, rollerAppliedVolts, rollerCurrent));
    inputs.rollerVelocityRotPerSec = rollerVelocity.getValueAsDouble();
    inputs.rollerAppliedVolts = rollerAppliedVolts.getValueAsDouble();
    inputs.rollerCurrentAmps = rollerCurrent.getValueAsDouble();
  }

  @Override
  public void setPivotPosition(double positionRotations) {
    pivotMotor.setControl(motionMagicRequest.withPosition(positionRotations));
  }

  @Override
  public void setPivotPositionFast(double positionRotations) {
    pivotMotor.setControl(positionRequest.withPosition(positionRotations));
  }

  @Override
  public void setPivotVoltage(double volts) {
    pivotMotor.setControl(pivotVoltageRequest.withOutput(volts));
  }

  @Override
  public void setRollerVoltage(double volts) {
    rollerMotor.setControl(rollerVoltageRequest.withOutput(volts));
  }
}
