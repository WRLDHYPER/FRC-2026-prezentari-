package frc.robot.subsystems;

import frc.robot.Constants;
import frc.robot.Constants.IntakeConstants;
import com.ctre.phoenix6.hardware.TalonFX;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class IntakeSubsystem extends SubsystemBase {

    // Define devices
    private TalonFX pivotMotor = new TalonFX(IntakeConstants.kPivotMotorID, Constants.kCanBus);
    private CANcoder pivotCANcoder = new CANcoder(IntakeConstants.kCANcoderID, Constants.kCanBus);
    private SparkFlex intakeMotor = new SparkFlex(IntakeConstants.kIntakeMotorID, MotorType.kBrushless);

    // Define configs
    private TalonFXConfiguration pivotMotorConfig = new TalonFXConfiguration();
    private SparkFlexConfig intakeMotorConfig = new SparkFlexConfig(); 

    // Define control modes
    private final PositionVoltage positionVoltageControl 
    = new PositionVoltage(0).withSlot(0).withEnableFOC(true);

    public IntakeSubsystem() {
        applyTalonFXconfig();
    }

    private void applyTalonFXconfig() {
        pivotMotorConfig.Slot0.kP = IntakeConstants.kP;
        pivotMotorConfig.Slot0.kI = IntakeConstants.kI;
        pivotMotorConfig.Slot0.kD = IntakeConstants.kD;
    } 
}