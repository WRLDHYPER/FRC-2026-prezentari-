package frc.robot.subsystems.shooter;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import edu.wpi.first.math.filter.Debouncer;
import frc.robot.Constants.ShooterConstants;

/**
 * Shooter IO implementation for four NEO Vortex SparkFlex controllers. Motors are split into a top
 * pair and a bottom pair; within each pair the right motor follows the left.
 */
public class ShooterIOSparkFlex implements ShooterIO {
  private final SparkFlex topLeft;
  private final SparkFlex topRight;
  private final SparkFlex bottomLeft;
  private final SparkFlex bottomRight;

  private final RelativeEncoder topEncoder;
  private final RelativeEncoder bottomEncoder;

  private final Debouncer topConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.kFalling);
  private final Debouncer bottomConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  public ShooterIOSparkFlex() {
    topLeft = new SparkFlex(ShooterConstants.TOP_LEFT_MOTOR_ID, MotorType.kBrushless);
    topRight = new SparkFlex(ShooterConstants.TOP_RIGHT_MOTOR_ID, MotorType.kBrushless);
    bottomLeft = new SparkFlex(ShooterConstants.BOTTOM_LEFT_MOTOR_ID, MotorType.kBrushless);
    bottomRight = new SparkFlex(ShooterConstants.BOTTOM_RIGHT_MOTOR_ID, MotorType.kBrushless);

    // Configure top leader
    SparkFlexConfig topLeaderConfig = new SparkFlexConfig();
    topLeaderConfig.idleMode(IdleMode.kCoast);
    topLeaderConfig.smartCurrentLimit((int) ShooterConstants.CURRENT_LIMIT_AMPS);
    topLeft.configure(
        topLeaderConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);

    // Configure top follower (mirrors leader, same direction)
    SparkFlexConfig topFollowerConfig = new SparkFlexConfig();
    topFollowerConfig.idleMode(IdleMode.kCoast);
    topFollowerConfig.smartCurrentLimit((int) ShooterConstants.CURRENT_LIMIT_AMPS);
    topFollowerConfig.follow(topLeft, false);
    topRight.configure(
        topFollowerConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);

    // Configure bottom leader
    SparkFlexConfig bottomLeaderConfig = new SparkFlexConfig();
    bottomLeaderConfig.idleMode(IdleMode.kCoast);
    bottomLeaderConfig.smartCurrentLimit((int) ShooterConstants.CURRENT_LIMIT_AMPS);
    bottomLeft.configure(
        bottomLeaderConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);

    // Configure bottom follower (mirrors leader, same direction)
    SparkFlexConfig bottomFollowerConfig = new SparkFlexConfig();
    bottomFollowerConfig.idleMode(IdleMode.kCoast);
    bottomFollowerConfig.smartCurrentLimit((int) ShooterConstants.CURRENT_LIMIT_AMPS);
    bottomFollowerConfig.follow(bottomLeft, false);
    bottomRight.configure(
        bottomFollowerConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);

    topEncoder = topLeft.getEncoder();
    bottomEncoder = bottomLeft.getEncoder();
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    inputs.topConnected =
        topConnectedDebounce.calculate(topLeft.getLastError() == com.revrobotics.REVLibError.kOk);
    inputs.topVelocityRotPerSec = topEncoder.getVelocity() / 60.0; // RPM → rot/s
    inputs.topAppliedVolts = topLeft.getAppliedOutput() * topLeft.getBusVoltage();
    inputs.topCurrentAmps = topLeft.getOutputCurrent();

    inputs.bottomConnected =
        bottomConnectedDebounce.calculate(
            bottomLeft.getLastError() == com.revrobotics.REVLibError.kOk);
    inputs.bottomVelocityRotPerSec = bottomEncoder.getVelocity() / 60.0; // RPM → rot/s
    inputs.bottomAppliedVolts = bottomLeft.getAppliedOutput() * bottomLeft.getBusVoltage();
    inputs.bottomCurrentAmps = bottomLeft.getOutputCurrent();
  }

  @Override
  public void setTopVoltage(double volts) {
    topLeft.setVoltage(volts);
  }

  @Override
  public void setBottomVoltage(double volts) {
    bottomLeft.setVoltage(volts);
  }

  /** Stop both flywheel pairs. */
  public void stopAll() {
    topLeft.setVoltage(0.0);
    bottomLeft.setVoltage(0.0);
  }
}
