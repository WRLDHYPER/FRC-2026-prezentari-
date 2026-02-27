package frc.robot.subsystems;

import java.util.Map;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import edu.wpi.first.networktables.GenericEntry;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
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
    private static final double homingSpeed = -0.1;
    private static final double homingCurrentThreshold = 5;

    // // Dashboard manual testing
    // ShuffleboardTab tab = Shuffleboard.getTab("Shooter");
    // GenericEntry voltage = tab.add("Voltage", 0.0)
    // .withWidget("Number Slider")
    // .withProperties(Map.of("min", 0.0, "max", 12.0))
    // .getEntry();
    
    private final PositionVoltage positionVoltageControl 
    = new PositionVoltage(0).withSlot(0).withEnableFOC(true);

    public ShooterSubsystem() {
        configureHoodMotor();
        configureShooterMotors();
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
        if (isHoodHoming) {
            double current = hoodMotor.getStatorCurrent().getValueAsDouble();
            SmartDashboard.putNumber("Shooter/Hood Homing Current", current);

            if (current >= homingCurrentThreshold) {
                hoodMotor.stopMotor();
                isHoodHoming = false;
                hoodMotor.setPosition(0);
            } else {
                hoodMotor.set(homingSpeed);
            }
        }   

        // setVoltage(voltage.getDouble(0.0)); // Dashboard manual testing

        SmartDashboard.putNumber("Shooter/Shooter Output", leftMotor.getAppliedOutput());
        SmartDashboard.putNumber("Shooter/Shooter Current", leftMotor.getOutputCurrent());
        SmartDashboard.putNumber("Shooter/Hood Position", hoodMotor.getPosition().getValueAsDouble());
    }

    private void configureHoodMotor() {
        var talonFXConfigs = new TalonFXConfiguration();
        var slot0Configs = talonFXConfigs.Slot0;
        
        slot0Configs.kP = 2;
        slot0Configs.kI = 0;
        slot0Configs.kD = 0;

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