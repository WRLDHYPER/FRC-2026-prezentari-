package frc.robot.commands;

import java.util.function.DoubleSupplier;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.HeadingPIDConstants;
import frc.robot.Constants.TransferConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.ShooterSubsystem;
import frc.robot.subsystems.TransferSubsystem;
import frc.robot.util.TunablePID;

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
    private double xSpeedLimiter = 0.5;
    private double ySpeedLimiter = 0.5;
    private DoubleSupplier xSpeed, ySpeed;
    private Timer warmUpShooterTimer = new Timer();
    private Timer waitSetPointTimer = new Timer();
    private Timer pivotMoveTimer = new Timer();
    private double timeToWarmUp = 0.5;
    private double timeToWaitSetPoint = 1.0;
    private double timeToFirstPivot = 3.0;
    private double timeToSecondPivot = 5.0;
    
    private PIDController headingController 
    = new PIDController(HeadingPIDConstants.kP, HeadingPIDConstants.kI, HeadingPIDConstants.kD);

    // // For live PID tunning
    // private TunablePID tunableHeading 
    // = new TunablePID("HeadingPID", HeadingPIDConstants.kP, HeadingPIDConstants.kI, HeadingPIDConstants.kD);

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
        headingController.setTolerance(Math.toRadians(1.5));
        warmUpShooterTimer.restart();
        waitSetPointTimer.restart();
        pivotMoveTimer.restart();
        intakeSubsystem.runIntake(0.0);
    }

    @Override
    public void execute() {
        // // For live PID tunning
        // tunableHeading.updateController(headingController);
        if (pivotMoveTimer.hasElapsed(timeToFirstPivot))
            intakeSubsystem.pivotIntake(IntakeConstants.kFirstRetractPos);

        if (pivotMoveTimer.hasElapsed(timeToSecondPivot)) {
            intakeSubsystem.runIntake(IntakeConstants.kCollectSpeed);
            intakeSubsystem.pivotIntake(IntakeConstants.kSecondRetractPos);
        }    

        robotPose = driveSubsystem.getState().Pose;

        // Get distance from hub and set shooter velocity & hood position accordingly
        distanceToHub = robotPose.getTranslation().getDistance(hubPose.getTranslation());
        targetVoltage = shooterSubsystem.calculateShotVoltage(distanceToHub);
        targetHoodPos = shooterSubsystem.calculateHoodPos(distanceToHub);
        shooterSubsystem.setVoltage(targetVoltage);
        shooterSubsystem.moveHood(targetHoodPos);

        // Lock heading to the hub
        deltaAngle = hubPose.getTranslation().minus(robotPose.getTranslation());
        targetHeading = deltaAngle.getAngle();
        targetRotationSpeed = MathUtil.clamp(
            headingController.calculate(robotPose.getRotation().getRadians(), targetHeading.getRadians()),-7.0, 7.0
        );

        if (warmUpShooterTimer.hasElapsed(timeToWarmUp)) 
            if (headingController.atSetpoint() || waitSetPointTimer.hasElapsed(timeToWaitSetPoint)) {
                //targetRotationSpeed = 0;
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
        // // For live PID tunning
        // SmartDashboard.putNumber("HeadingPID/Setpoint", targetHeading.getRadians());
        // SmartDashboard.putNumber("HeadingPID/Measurement", robotPose.getRotation().getRadians());
        // SmartDashboard.putNumber("HeadingPID/Error", headingController.getError());
        // SmartDashboard.putNumber("HeadingPID/Output", targetRotationSpeed);
    }

    @Override
    public void end(boolean interrupted) {
        warmUpShooterTimer.stop();
        warmUpShooterTimer.reset();
        waitSetPointTimer.stop();
        waitSetPointTimer.reset();
        pivotMoveTimer.stop();
        pivotMoveTimer.reset();

        intakeSubsystem.pivotIntake(IntakeConstants.kIntakePos);
        intakeSubsystem.runIntake(IntakeConstants.kCollectSpeed);
        shooterSubsystem.stopShooter();
        transferSubsystem.stopTransfer();

        driveSubsystem.setControl(
            drive.withVelocityX(0)
            .withVelocityY(0)
            .withRotationalRate(0)
        );
    }
}