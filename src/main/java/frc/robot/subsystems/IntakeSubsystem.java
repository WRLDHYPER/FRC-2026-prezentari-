package frc.robot.subsystems;

import frc.robot.Constants;
import frc.robot.Constants.IntakeConstants;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class IntakeSubsystem extends SubsystemBase {
    private TalonFX pivotMotor = new TalonFX(IntakeConstants.kPivotMotorID, Constants.kCanBus);
    private CANcoder pivotCANcoder = new CANcoder(IntakeConstants.kCANcoderID, Constants.kCanBus);
    private SparkFlex intakeMotor = new SparkFlex(IntakeConstants.kIntakeMotorID, MotorType.kBrushless);

    private SparkFlexConfig intakeMotorConfig = new SparkFlexConfig();

    private final PositionVoltage positionVoltageControl
        = new PositionVoltage(0).withSlot(0).withEnableFOC(true);
    private final MotionMagicVoltage motionMagicControl
        = new MotionMagicVoltage(0).withSlot(0).withEnableFOC(true);

    // Pivot stall protection
    private double targetPivotPos = IntakeConstants.kStowedPos;
    private double safePivotPos = IntakeConstants.kStowedPos;
    private boolean isProtectionTriggered = false;
    private final Timer inrushDebounceTimer = new Timer();
    private boolean monitoringActive = false;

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
        // Only reset protection state and debounce timer if this is a new target
        if (position != targetPivotPos) {
            safePivotPos = targetPivotPos; // Last successfully commanded position becomes the safe fallback
            targetPivotPos = position;
            isProtectionTriggered = false;
            monitoringActive = false;
            inrushDebounceTimer.restart();
        }

        if (!isProtectionTriggered) {
            pivotMotor.setControl(positionVoltageControl.withPosition(position));
        }

        intakeMotor.set(0);
    }

    public void pivotIntakeSlow(double position) {
        pivotMotor.setControl(motionMagicControl.withPosition(position));
    }

    @Override
    public void periodic() {
        // Activate current monitoring after inrush debounce window has passed
        if (!monitoringActive && inrushDebounceTimer.hasElapsed(IntakeConstants.kPivotInrushDebounceTime)) {
            monitoringActive = true;
        }

        if (monitoringActive && !isProtectionTriggered) {
            double pivotCurrent = pivotMotor.getStatorCurrent().getValueAsDouble();
            double pivotPos = pivotMotor.getPosition().getValueAsDouble();
            boolean nearTarget = Math.abs(pivotPos - targetPivotPos) < IntakeConstants.kPivotAtTargetTolerance;

            // Only trigger protection if current is high AND pivot hasn't reached its target yet
            if (pivotCurrent > IntakeConstants.kPivotStallCurrentThreshold && !nearTarget) {
                isProtectionTriggered = true;
                pivotMotor.setControl(positionVoltageControl.withPosition(safePivotPos));
                monitoringActive = false;
            }
        }

        SmartDashboard.putNumber("Intake/Pivot Motor Pos", pivotMotor.getPosition().getValueAsDouble());
        SmartDashboard.putNumber("Intake/Pivot Stator Current", pivotMotor.getStatorCurrent().getValueAsDouble());
        SmartDashboard.putNumber("Intake/CANCoder Pos", pivotCANcoder.getAbsolutePosition().getValueAsDouble());
        SmartDashboard.putNumber("Intake/Intake Speed", intakeMotor.getAppliedOutput());
        SmartDashboard.putNumber("Intake/Intake Current", intakeMotor.getOutputCurrent());
        SmartDashboard.putBoolean("Intake/Pivot Protection Triggered", isProtectionTriggered);
        SmartDashboard.putBoolean("Intake/Pivot Monitoring Active", monitoringActive);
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

        talonFXConfigs.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
        talonFXConfigs.Feedback.FeedbackRemoteSensorID = IntakeConstants.kCANcoderID;
        talonFXConfigs.Feedback.RotorToSensorRatio = IntakeConstants.kMotorToCoderRatio;

        pivotMotor.getConfigurator().apply(talonFXConfigs);
    }

    private void configureIntakeMotor() {
        intakeMotorConfig
            .idleMode(IdleMode.kCoast)
            .inverted(false)
            .smartCurrentLimit(60);

        intakeMotor.configure(intakeMotorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }
}