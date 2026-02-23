package frc.robot.commands;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.IntakeConstants;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.ShooterSubsystem;
import frc.robot.subsystems.TransferSubsystem;

public class ShootCommand extends Command {
    
    private ShooterSubsystem shooterSubsystem;
    private TransferSubsystem transferSubsystem;
    private IntakeSubsystem intakeSubsystem;

    private boolean intakeUp = false;
    private double lastToggleTime = 0;

    public ShootCommand(ShooterSubsystem shooterSubsystem, TransferSubsystem transferSubsystem, 
    IntakeSubsystem intakeSubsystem) {
        this.shooterSubsystem = shooterSubsystem;
        this.transferSubsystem = transferSubsystem;
        this.intakeSubsystem = intakeSubsystem;
        addRequirements(shooterSubsystem, transferSubsystem, intakeSubsystem);
    }

    @Override
    public void initialize() {
    }

    @Override
    public void execute() {
        // Shake intake to prevent jamming
        double now = Timer.getFPGATimestamp();

        if (now - lastToggleTime >= 0.5) {
            intakeUp = !intakeUp;
            lastToggleTime = now;
            
        if (intakeUp)
            intakeSubsystem.pivotIntake(IntakeConstants.kIntakePos);
        else
            intakeSubsystem.pivotIntake(IntakeConstants.kShakePos);
        }
    }

    @Override
    public void end(boolean interrupted) {
        shooterSubsystem.stopShooter();
        transferSubsystem.stopTransfer();
    }
}
