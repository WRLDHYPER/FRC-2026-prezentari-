package frc.robot.subsystems;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.ClimbConstants;

public class ClimbSubsystem extends SubsystemBase {

    private TalonFX leftMotor = new TalonFX(ClimbConstants.kLeftMotorID, Constants.kCanBus);
    private TalonFX rightMotor = new TalonFX(ClimbConstants.kRightMotorID, Constants.kCanBus);

    private final PositionVoltage positionVoltageControl
    = new PositionVoltage(0).withSlot(0).withEnableFOC(true);

    private final StatusSignal<Angle> leftMotorPos;
    private final StatusSignal<Angle> rightMotorPos;
    private final StatusSignal<Current> leftMotorCurrent;

    public ClimbSubsystem() {
        configureClimbMotors();
        leftMotorPos = leftMotor.getPosition();
        rightMotorPos = rightMotor.getPosition();
        leftMotorCurrent = leftMotor.getSupplyCurrent();
    }

    public void moveClimb(double position) {
        leftMotor.setControl(positionVoltageControl.withPosition(position));
    }

    @Override
    public void periodic() {
        // BaseStatusSignal.refreshAll(leftMotorPos, rightMotorPos, leftMotorCurrent);
        // SmartDashboard.putNumber("Climb/LeftMotor Pos: ", leftMotorPos.getValueAsDouble());
        // SmartDashboard.putNumber("Climb/RightMotor Pos: ", rightMotorPos.getValueAsDouble());
        // SmartDashboard.putNumber("Climb/LeftMotor Current: ", leftMotorCurrent.getValueAsDouble());
    }

    private void configureClimbMotors() {
        var talonFXConfigs = new TalonFXConfiguration();
        var slot0Configs = talonFXConfigs.Slot0;
        
        slot0Configs.kP = 1;
        slot0Configs.kI = 0;
        slot0Configs.kD = 0;

        talonFXConfigs.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        talonFXConfigs.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

        talonFXConfigs.CurrentLimits.StatorCurrentLimit = 120;
        talonFXConfigs.CurrentLimits.SupplyCurrentLimit = 80;
        talonFXConfigs.CurrentLimits.SupplyCurrentLowerLimit = 40;
        talonFXConfigs.CurrentLimits.StatorCurrentLimitEnable = true;
        talonFXConfigs.CurrentLimits.SupplyCurrentLimitEnable = true;
        talonFXConfigs.CurrentLimits.SupplyCurrentLowerTime = 1;

        leftMotor.getConfigurator().apply(talonFXConfigs);
        rightMotor.getConfigurator().apply(talonFXConfigs);
        rightMotor.setControl(new Follower(leftMotor.getDeviceID(), MotorAlignmentValue.Aligned));

        // Reset encoder position at start
        leftMotor.setPosition(0);
        rightMotor.setPosition(0);
    }
}