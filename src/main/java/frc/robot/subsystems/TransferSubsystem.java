package frc.robot.subsystems;

import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.TransferConstants;

public class TransferSubsystem extends SubsystemBase {

    private SparkFlex spindexerMotor = new SparkFlex(TransferConstants.kSpindexerMotorID, MotorType.kBrushless);
    private SparkFlex feederMotor = new SparkFlex(TransferConstants.kFeederMotorID, MotorType.kBrushless);

    private SparkFlexConfig spindexerMotorConfig = new SparkFlexConfig();
    private SparkFlexConfig feederMotorConfig = new SparkFlexConfig();
    
    public TransferSubsystem() {
        configureTransferMotors();
    }

    public void runTransfer(double spindexerPow, double feederPow) {
        spindexerMotor.set(spindexerPow);
        feederMotor.set(feederPow);
    }

    public void runSpindexer(double speed) {
        spindexerMotor.set(speed);
    }

    public void runFeeder(double speed) {
        feederMotor.set(speed);
    }

    public void stopTransfer() {
        spindexerMotor.set(0);
        feederMotor.set(0);
    }

    @Override
    public void periodic() {}

    private void configureTransferMotors() {
        spindexerMotorConfig
            .idleMode(IdleMode.kCoast)
            .inverted(true)
            .smartCurrentLimit(40);
        
        spindexerMotor.configure(spindexerMotorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        feederMotorConfig
            .idleMode(IdleMode.kCoast)
            .inverted(true)
            .smartCurrentLimit(40);

        feederMotor.configure(feederMotorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }
}