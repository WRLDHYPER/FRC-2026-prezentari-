package frc.robot.subsystems;

import frc.robot.Constants;
import frc.robot.Constants.IntakeConstants;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class IntakeSubsystem extends SubsystemBase {
    private double lastSafePivotPos = 0.0;
    private boolean isPivotOvercurrent = false;
    private static final double statorOvercurrentThreshold = 80.0; // Amps

    private TalonFX pivotMotor = new TalonFX(IntakeConstants.kPivotMotorID, Constants.kCanBus);
    private CANcoder pivotCANcoder = new CANcoder(IntakeConstants.kCANcoderID, Constants.kCanBus);
    private SparkFlex intakeMotor = new SparkFlex(IntakeConstants.kIntakeMotorID, MotorType.kBrushless);

    private SparkFlexConfig intakeMotorConfig = new SparkFlexConfig();

    private final PositionVoltage positionVoltageControl 
    = new PositionVoltage(0).withSlot(0).withEnableFOC(true);
    private final MotionMagicVoltage motionMagicControl 
    = new MotionMagicVoltage(0).withSlot(0).withEnableFOC(true);

    public IntakeSubsystem() {
        configurePivotMotor();
        configureIntakeMotor();
    }

    public void runIntake(double speed) {
        intakeMotor.set(speed);
    }

    public void stopIntake() {
        intakeMotor.set(0);
    }

    public void pivotIntake(double position) {
        if (!isPivotOvercurrent)
            pivotMotor.setControl(positionVoltageControl.withPosition(position));
    }

    public void pivotIntakeSlow(double position) {
        if (!isPivotOvercurrent)
            pivotMotor.setControl(motionMagicControl.withPosition(position));
    }

    @Override
    public void periodic() {
        double statorCurrent = pivotMotor.getStatorCurrent().getValueAsDouble();
        double currentPosition = pivotMotor.getPosition().getValueAsDouble();

        if (!isPivotOvercurrent && statorCurrent < statorOvercurrentThreshold) {
            // Motor is running normally - keep updating our safe position reference
            lastSafePivotPos = currentPosition;
        } else if (statorCurrent >= statorOvercurrentThreshold) {
            // Overcurrent detected - flag it and return to last safe position
            isPivotOvercurrent = true;
            pivotMotor.setControl(positionVoltageControl.withPosition(lastSafePivotPos));
        }

        // Clear the overcurrent flag once we're back near the safe position and current has dropped
        if (isPivotOvercurrent 
            && statorCurrent < statorOvercurrentThreshold * 0.75  // 25% hysteresis band
            && Math.abs(currentPosition - lastSafePivotPos) < 0.02) {
                isPivotOvercurrent = false;
        }
     
        SmartDashboard.putNumber("Intake/Pivot Motor Pos", pivotMotor.getPosition().getValueAsDouble());
        SmartDashboard.putNumber("Intake/Intake Speed", intakeMotor.getAppliedOutput());
        SmartDashboard.putNumber("Intake/Intake Current", intakeMotor.getOutputCurrent());
    }

    private void configurePivotMotor() {
        var talonFXConfigs = new TalonFXConfiguration();
        var slot0Configs = talonFXConfigs.Slot0;
        
        slot0Configs.kP = 20;
        slot0Configs.kI = 3.5;
        slot0Configs.kD = 0;

        talonFXConfigs.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        talonFXConfigs.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

        talonFXConfigs.CurrentLimits.StatorCurrentLimit = 120;
        talonFXConfigs.CurrentLimits.SupplyCurrentLimit = 80;
        talonFXConfigs.CurrentLimits.SupplyCurrentLowerLimit = 40;
        talonFXConfigs.CurrentLimits.StatorCurrentLimitEnable = true;
        talonFXConfigs.CurrentLimits.SupplyCurrentLimitEnable = true;
        talonFXConfigs.CurrentLimits.SupplyCurrentLowerTime = 1;

        talonFXConfigs.MotionMagic.MotionMagicCruiseVelocity = 25; // rotations/sec
        talonFXConfigs.MotionMagic.MotionMagicAcceleration = 25;   // rotations/sec²
        
        pivotMotor.getConfigurator().apply(talonFXConfigs);
        pivotMotor.setPosition((pivotCANcoder.getAbsolutePosition().getValueAsDouble() * IntakeConstants.kMotorToCoderRatio));
    }
    
    private void configureIntakeMotor() {
        intakeMotorConfig
            .idleMode(IdleMode.kCoast)
            .inverted(false)
            .smartCurrentLimit(60);

        intakeMotor.configure(intakeMotorConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);
    }
}