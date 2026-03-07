package frc.robot.subsystems;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.ShooterConstants;

public class ShooterSubsystem extends SubsystemBase {

    private SparkFlex leftMotor = new SparkFlex(ShooterConstants.kLeftMotorID, MotorType.kBrushless);
    private SparkFlex rightMotor = new SparkFlex(ShooterConstants.kRightMotorID, MotorType.kBrushless);
    private TalonFX hoodMotor = new TalonFX(ShooterConstants.kHoodMotorID, Constants.kCanBus);

    private SparkFlexConfig leftMotorConfig = new SparkFlexConfig();
    private SparkFlexConfig rightMotorConfig = new SparkFlexConfig();

    private boolean isHoodHoming = false;
    private static final double homingSpeed = -0.05;
    private static final double homingCurrentThreshold = 15;

    private final PositionVoltage positionVoltageControl
    = new PositionVoltage(0).withSlot(0).withEnableFOC(true);

    private final StatusSignal<Angle> hoodPos;
    private final StatusSignal<Current> hoodStatorCurrent;

    public ShooterSubsystem() {
        configureHoodMotor();
        configureShooterMotors();
        hoodPos = hoodMotor.getPosition();
        hoodStatorCurrent = hoodMotor.getStatorCurrent();
    }

    public void setVoltage(double voltage) {
        leftMotor.setVoltage(voltage);
    }

    public void moveHood(double position) {
        hoodMotor.setControl(positionVoltageControl.withPosition(position));
    }

    public void stopShooter() {
        leftMotor.setVoltage(0);
        hoodMotor.setControl(positionVoltageControl.withPosition(0));
    }

    public void idleShooter() {
        leftMotor.setVoltage(ShooterConstants.kIdleVoltage);
        hoodMotor.setControl(positionVoltageControl.withPosition(0));
    }

    public double calculateShotVoltage(double distanceMeters) {
        return ShooterConstants.voltageMap.get(distanceMeters);
    }

    public double calculateHoodPos(double distanceMeters) {
        return ShooterConstants.hoodMap.get(distanceMeters);
    }

    public void resetHoodPos() {
        isHoodHoming = true;
    }

    @Override
    public void periodic() {
        // Hood homing routine

        // if (isHoodHoming) {
        //     double current = hoodStatorCurrent.getValueAsDouble();
        //     SmartDashboard.putNumber("Shooter/Hood Homing Current", current);

        //     if (current >= homingCurrentThreshold) {
        //         hoodMotor.stopMotor();
        //         isHoodHoming = false;
        //         hoodMotor.setPosition(0);
        //     } else {
        //         hoodMotor.set(homingSpeed);
        //     }
        // }

        // BaseStatusSignal.refreshAll(hoodPos, hoodStatorCurrent);
        // SmartDashboard.putNumber("Shooter/Shooter Output", leftMotor.getAppliedOutput());
        // SmartDashboard.putNumber("Shooter/Shooter Current", leftMotor.getOutputCurrent());
        // SmartDashboard.putNumber("Shooter/Hood Position", hoodPos.getValueAsDouble());
    }

    private void configureHoodMotor() {
        var talonFXConfigs = new TalonFXConfiguration();
        var slot0Configs = talonFXConfigs.Slot0;
        
        slot0Configs.kP = 4.9;
        slot0Configs.kI = 0;
        slot0Configs.kD = 0.1;

        talonFXConfigs.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        talonFXConfigs.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

        talonFXConfigs.CurrentLimits.StatorCurrentLimit = 120;
        talonFXConfigs.CurrentLimits.SupplyCurrentLimit = 80;
        talonFXConfigs.CurrentLimits.SupplyCurrentLowerLimit = 40;
        talonFXConfigs.CurrentLimits.StatorCurrentLimitEnable = true;
        talonFXConfigs.CurrentLimits.SupplyCurrentLimitEnable = true;
        talonFXConfigs.CurrentLimits.SupplyCurrentLowerTime = 1;
        
        hoodMotor.getConfigurator().apply(talonFXConfigs);

        // Reset encoder position at start
        hoodMotor.setPosition(0);
    }

    private void configureShooterMotors() {
        leftMotorConfig
            .idleMode(IdleMode.kCoast)
            .inverted(true)
            .smartCurrentLimit(80);

        rightMotorConfig
            .idleMode(IdleMode.kCoast)
            .inverted(true)
            .smartCurrentLimit(80)
            .follow(leftMotor.getDeviceId(), true);    

        leftMotor.configure(leftMotorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        rightMotor.configure(rightMotorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }
}