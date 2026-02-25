package frc.robot.commands;

import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.ShooterSubsystem;
import frc.robot.subsystems.TransferSubsystem;

public class ShootCommand extends Command {
    
    private ShooterSubsystem shooterSubsystem;
    private TransferSubsystem transferSubsystem;
    private IntakeSubsystem intakeSubsystem;
    private CommandSwerveDrivetrain driveSubsystem;
    private SwerveRequest.RobotCentric drive 
    = new SwerveRequest.RobotCentric().withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    private Pose2d robotPose;
    private Translation2d robotTranslation = robotPose.getTranslation();
    private Translation2d targetTranslation = new Translation2d(0, 0);
    private Translation2d delta;
    private Rotation2d targetAngle = new Rotation2d(delta.getX(), delta.getY());
    private double targetVelocity = 0;
    private double targetHoodPos = 0; 
    private double rotationSpeed;

    private PIDController headingController = new PIDController(10, 0, 0);

    private boolean intakeUp = false;
    private double lastToggleTime = 0;
    private String allianceColor;
    private double now;

    public ShootCommand(ShooterSubsystem shooterSubsystem, TransferSubsystem transferSubsystem, 
    IntakeSubsystem intakeSubsystem, CommandSwerveDrivetrain driveSubsystem, String allianceColor) {
        this.shooterSubsystem = shooterSubsystem;
        this.transferSubsystem = transferSubsystem;
        this.intakeSubsystem = intakeSubsystem;
        this.driveSubsystem = driveSubsystem;
        this.allianceColor = allianceColor;
        addRequirements(shooterSubsystem, transferSubsystem, intakeSubsystem, driveSubsystem);
    }

    @Override
    public void initialize() {
        if (allianceColor.equals("red"))
            targetTranslation = Constants.redHubPose;
        else targetTranslation = Constants.blueHubPose;

        headingController.enableContinuousInput(-Math.PI, Math.PI);
    }

    @Override
    public void execute() {
        robotPose = driveSubsystem.getState().Pose;

        // // Shake intake to prevent jamming
        // now = Timer.getFPGATimestamp();

        // if (now - lastToggleTime >= 0.5) {
        //     intakeUp = !intakeUp;
        //     lastToggleTime = now;
            
        // if (intakeUp)
        //     intakeSubsystem.pivotIntake(IntakeConstants.kIntakePos);
        // else
        //     intakeSubsystem.pivotIntake(IntakeConstants.kShakePos);
        // }

        // Range the goal
        targetVelocity = shooterSubsystem.calculateVelocity(robotTranslation.getDistance(targetTranslation));
        targetHoodPos = shooterSubsystem.calculateHoodPos(robotTranslation.getDistance(targetTranslation));

        // shooterSubsystem.setVelocity(targetVelocity);
        // shooterSubsystem.moveHood(targetHoodPos);

        // Aim to the goal
        // delta = targetTranslation.minus(robotTranslation);
        // rotationSpeed = headingController.calculate(robotPose.getRotation().getRadians(), targetAngle.getRadians());
        // driveSubsystem.setControl(
        //     drive.withVelocityX(0)
        //     .withVelocityY(0)
        //     .withRotationalRate(rotationSpeed)
        // );

        SmartDashboard.putNumber("Target Velocity:", targetVelocity);
        SmartDashboard.putNumber("Target Hood Pos:", targetHoodPos);
        SmartDashboard.putNumber("Rotation speed: ", rotationSpeed);
        SmartDashboard.updateValues();
    }

    @Override
    public void end(boolean interrupted) {
        shooterSubsystem.stopShooter();
        transferSubsystem.stopTransfer();

        // driveSubsystem.setControl(
        //     drive.withVelocityX(0)
        //     .withVelocityY(0)
        //     .withRotationalRate(0)
        // );
    }
}
