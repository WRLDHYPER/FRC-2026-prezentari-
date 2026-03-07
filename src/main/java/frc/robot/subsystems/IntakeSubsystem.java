package frc.robot.subsystems;

import frc.robot.Constants;
import frc.robot.Constants.IntakeConstants;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class IntakeSubsystem extends SubsystemBase {
    private TalonFX pivotMotor = new TalonFX(IntakeConstants.kPivotMotorID, Constants.kCanBus);
    private CANcoder pivotCanCoder = new CANcoder(IntakeConstants.kCANcoderID, Constants.kCanBus);
    private SparkFlex intakeMotor = new SparkFlex(IntakeConstants.kIntakeMotorID, MotorType.kBrushless);

    private SparkFlexConfig intakeMotorConfig = new SparkFlexConfig();

    private final PositionVoltage positionVoltageControl
        = new PositionVoltage(0).withSlot(0).withEnableFOC(true);

    private final StatusSignal<Angle> pivotPos;
    private final StatusSignal<Current> pivotStatorCurrent;

    public IntakeSubsystem() {
        configurePivotMotor();
        configureIntakeMotor();
        pivotPos = pivotMotor.getPosition();
        pivotStatorCurrent = pivotMotor.getStatorCurrent();
    }

    public void runIntake(double speed) {
        intakeMotor.set(speed);
    }

    public void stopIntake() {
        intakeMotor.set(0);
    }

    public void pivotIntake(double position) {
        pivotMotor.setControl(positionVoltageControl.withPosition(position));
    }

    @Override
    public void periodic() {
        SmartDashboard.putBoolean("IntakeOn", intakeMotor.getAppliedOutput() > 0 ? true : false);
        // BaseStatusSignal.refreshAll(pivotPos, pivotStatorCurrent);
        // SmartDashboard.putNumber("Intake/Pivot Motor Pos", pivotPos.getValueAsDouble());
        // SmartDashboard.putNumber("Intake/Pivot Stator Current", pivotStatorCurrent.getValueAsDouble());
        // SmartDashboard.putNumber("Intake/Intake Speed", intakeMotor.getAppliedOutput());
        // SmartDashboard.putNumber("Intake/Intake Current", intakeMotor.getOutputCurrent());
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
        talonFXConfigs.CurrentLimits.SupplyCurrentLowerLimit = 60;
        talonFXConfigs.CurrentLimits.StatorCurrentLimitEnable = true;
        talonFXConfigs.CurrentLimits.SupplyCurrentLimitEnable = true;
        talonFXConfigs.CurrentLimits.SupplyCurrentLowerTime = 1;

        pivotMotor.getConfigurator().apply(talonFXConfigs);
        pivotMotor.setPosition(pivotCanCoder.getAbsolutePosition().getValueAsDouble() * IntakeConstants.kMotorToCoderRatio);
    }

    private void configureIntakeMotor() {
        intakeMotorConfig
            .idleMode(IdleMode.kCoast)
            .inverted(false)
            .smartCurrentLimit(80);

        intakeMotor.configure(intakeMotorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }
}