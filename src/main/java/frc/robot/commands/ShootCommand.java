package frc.robot.commands;

import java.util.function.DoubleSupplier;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.ShootCommandConstants;
import frc.robot.Constants.TransferConstants;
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

    // All distances are in meters, all angles are in radians
    private Pose2d robotPose;
    private Pose2d hubPose;
    private Translation2d deltaAngle;
    private double distanceToHub;
    private double targetVoltage;
    private double targetHoodPos; 
    private double targetRotationSpeed;
    private Rotation2d targetHeading;
    
    private PIDController headingController 
    = new PIDController(ShootCommandConstants.kHeadingkP, ShootCommandConstants.kHeadingkI, ShootCommandConstants.kHeadingkD);

    private boolean intakeUp = false;
    private double lastToggleTime = 0;
    private double now;
    private double xSpeedLimiter = 0.75;
    private double ySpeedLimiter = 0.75;
    private DoubleSupplier xSpeed, ySpeed;

    public ShootCommand(ShooterSubsystem shooterSubsystem, TransferSubsystem transferSubsystem, 
    IntakeSubsystem intakeSubsystem, CommandSwerveDrivetrain driveSubsystem,
    DoubleSupplier xSpeed, DoubleSupplier ySpeed) {
        this.shooterSubsystem = shooterSubsystem;
        this.transferSubsystem = transferSubsystem;
        this.intakeSubsystem = intakeSubsystem;
        this.driveSubsystem = driveSubsystem;
        this.xSpeed = xSpeed;
        this.ySpeed = ySpeed;
        addRequirements(shooterSubsystem, transferSubsystem, intakeSubsystem, driveSubsystem);
    }

    @Override
    public void initialize() {
        var alliance = DriverStation.getAlliance();
        
        if (alliance.isPresent()) {
            hubPose = alliance.get() == DriverStation.Alliance.Red 
            ? Constants.kRedHubPose 
            : Constants.kBlueHubPose;
    }

        headingController.enableContinuousInput(-Math.PI, Math.PI);
        headingController.setTolerance(Math.toRadians(0.5));
        targetRotationSpeed = MathUtil.clamp(targetRotationSpeed, -3.0, 3.0);
    }

    @Override
    public void execute() {
        robotPose = driveSubsystem.getState().Pose;

        // // Shake intake to prevent jamming
        // now = Timer.getFPGATimestamp();

        // if (now - lastToggleTime >= 0.5) {
        //     intakeUp = !intakeUp;
        //     lastToggleTime = now;
            
        //     if (intakeUp)
        //         intakeSubsystem.pivotIntake(IntakeConstants.kIntakePos);
        //     else
        //         intakeSubsystem.pivotIntake(IntakeConstants.kShakePos);
        // }

        // Get distance from hub and set shooter velocity & hood position accordingly
        distanceToHub = robotPose.getTranslation().getDistance(hubPose.getTranslation());
        targetVoltage = shooterSubsystem.calculateShotVoltage(distanceToHub);
        targetHoodPos = shooterSubsystem.calculateHoodPos(distanceToHub);
        shooterSubsystem.setVoltage(targetVoltage);
        shooterSubsystem.moveHood(targetHoodPos);

        // Lock heading to the hub
        deltaAngle = hubPose.getTranslation().minus(robotPose.getTranslation());
        targetHeading = deltaAngle.getAngle();
        targetRotationSpeed = headingController.calculate(robotPose.getRotation().getRadians(), targetHeading.getRadians());

        if (headingController.atSetpoint()) {
            targetRotationSpeed = 0;
            transferSubsystem.runTransfer(TransferConstants.kSpindexerSpeed, TransferConstants.kFeederSpeed);
        }

        driveSubsystem.setControl(
            drive.withVelocityX(xSpeed.getAsDouble() * xSpeedLimiter)
            .withVelocityY(ySpeed.getAsDouble() * ySpeedLimiter)
            .withRotationalRate(targetRotationSpeed)
        );

        SmartDashboard.putNumber("ShootCommand/Target voltage", targetVoltage);
        SmartDashboard.putNumber("ShootCommand/Target hood pos", targetHoodPos);
        SmartDashboard.putNumber("ShootCommand/Distance to hub", distanceToHub);
        SmartDashboard.putNumber("ShootCommand/Angle to hub", targetHeading.getDegrees() - robotPose.getRotation().getDegrees());
        SmartDashboard.putNumber("ShootCommand/Target Rotation Speed (rads)", targetRotationSpeed);
    }

    @Override
    public void end(boolean interrupted) {
        shooterSubsystem.stopShooter();
        transferSubsystem.stopTransfer();

        driveSubsystem.setControl(
            drive.withVelocityX(0)
            .withVelocityY(0)
            .withRotationalRate(0)
        );
    }
}