package frc.robot.commands;

import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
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

public class ShootCommand extends Command {

    private ShooterSubsystem shooterSubsystem;
    private TransferSubsystem transferSubsystem;
    private IntakeSubsystem intakeSubsystem;
    private CommandSwerveDrivetrain driveSubsystem;

    private SwerveRequest.RobotCentric drive
        = new SwerveRequest.RobotCentric().withDriveRequestType(DriveRequestType.OpenLoopVoltage);
    // X-lock request: steers all four modules into an X pattern to resist pushing
    private SwerveRequest.SwerveDriveBrake xLock = new SwerveRequest.SwerveDriveBrake();

    // All distances are in meters - all angles are in radians
    private Pose2d hubPose;
    private double targetVoltage;
    private double targetHoodPos;
    private Rotation2d targetHeading;

    private Timer warmUpShooterTimer = new Timer();
    private Timer waitSetPointTimer = new Timer();
    private Timer pivotMoveTimer = new Timer();
    private double timeToWarmUp = 0.5;
    private double timeToWaitSetPoint = 1.25;
    private double timeToFirstPivot = 3.0;
    private double timeToSecondPivot = 5.0;

    private ProfiledPIDController headingController = new ProfiledPIDController(
        HeadingPIDConstants.kP, HeadingPIDConstants.kI, HeadingPIDConstants.kD,
        new TrapezoidProfile.Constraints(
            HeadingPIDConstants.kMaxAngularVelocity,
            HeadingPIDConstants.kMaxAngularAcceleration
        )
    );

    public ShootCommand(ShooterSubsystem shooterSubsystem, TransferSubsystem transferSubsystem,
        IntakeSubsystem intakeSubsystem, CommandSwerveDrivetrain driveSubsystem) {
        this.shooterSubsystem = shooterSubsystem;
        this.transferSubsystem = transferSubsystem;
        this.intakeSubsystem = intakeSubsystem;
        this.driveSubsystem = driveSubsystem;
        addRequirements(shooterSubsystem, transferSubsystem, intakeSubsystem, driveSubsystem);
    }

    @Override
    public void initialize() {
        // Safe default to blue if alliance is unavailable
        var alliance = DriverStation.getAlliance();
        hubPose = (alliance.isPresent() && alliance.get() == DriverStation.Alliance.Red)
            ? Constants.kRedHubPose
            : Constants.kBlueHubPose;

        headingController.enableContinuousInput(-Math.PI, Math.PI);
        headingController.setTolerance(Math.toRadians(1.25));
        headingController.reset(driveSubsystem.getState().Pose.getRotation().getRadians());

        warmUpShooterTimer.restart();
        waitSetPointTimer.restart();
        pivotMoveTimer.restart();
        intakeSubsystem.stopIntake();
    }

    @Override
    public void execute() {
        if (pivotMoveTimer.hasElapsed(timeToFirstPivot))
            intakeSubsystem.pivotIntake(IntakeConstants.kFirstRetractPos);

        if (pivotMoveTimer.hasElapsed(timeToSecondPivot)) {
            intakeSubsystem.pivotIntake(IntakeConstants.kSecondRetractPos);
            intakeSubsystem.runIntake(IntakeConstants.kCollectSpeed);
        }

        Pose2d robotPose = driveSubsystem.getState().Pose;

        // Get distance from hub and set shooter velocity & hood position accordingly
        double distanceToHub = robotPose.getTranslation().getDistance(hubPose.getTranslation());
        targetVoltage = shooterSubsystem.calculateShotVoltage(distanceToHub);
        targetHoodPos = shooterSubsystem.calculateHoodPos(distanceToHub);
        shooterSubsystem.setVoltage(targetVoltage);
        shooterSubsystem.moveHood(targetHoodPos);

        // Lock heading to the hub
        Translation2d deltaAngle = hubPose.getTranslation().minus(robotPose.getTranslation());
        targetHeading = deltaAngle.getAngle();
        double rotationSpeed = MathUtil.clamp(
            headingController.calculate(robotPose.getRotation().getRadians(), targetHeading.getRadians()),
            -HeadingPIDConstants.kMaxAngularVelocity, HeadingPIDConstants.kMaxAngularVelocity
        );

        boolean shooterWarmedUp = warmUpShooterTimer.hasElapsed(timeToWarmUp);
        // waitSetPointTimer fallback: fire the shot if heading takes too long to settle
        boolean headingReady = headingController.atSetpoint() || waitSetPointTimer.hasElapsed(timeToWaitSetPoint);
        boolean isShooting = shooterWarmedUp && headingReady;

        if (isShooting) {
            // Shooter is firing: X-lock the modules to resist being pushed off target
            driveSubsystem.setControl(xLock);
            transferSubsystem.runTransfer(TransferConstants.kSpindexerSpeed, TransferConstants.kFeederSpeed);
        } else {
            // Still warming up or aligning
            driveSubsystem.setControl(
                drive.withVelocityX(0)
                    .withVelocityY(0)
                    .withRotationalRate(rotationSpeed)
            );
        }

        SmartDashboard.putBoolean("ShootCommand/ShooterWarmedUp", shooterWarmedUp);
        SmartDashboard.putBoolean("ShootCommand/HeadingAtSetpoint", headingReady);
        SmartDashboard.putBoolean("ShootCommand/IsShooting", isShooting);
        SmartDashboard.putNumber("ShootCommand/Target voltage", targetVoltage);
        SmartDashboard.putNumber("ShootCommand/Target hood pos", targetHoodPos);
        SmartDashboard.putNumber("ShootCommand/Distance to hub", distanceToHub);
        SmartDashboard.putNumber("ShootCommand/Angle to hub", Math.toDegrees(headingController.getPositionError()));
        SmartDashboard.putNumber("ShootCommand/Angular velocity error", Math.toDegrees(headingController.getVelocityError()));
        SmartDashboard.putNumber("HeadingPID/Setpoint", targetHeading.getRadians());
        SmartDashboard.putNumber("HeadingPID/Measurement", robotPose.getRotation().getRadians());
        SmartDashboard.putNumber("HeadingPID/Error", headingController.getPositionError());
        SmartDashboard.putNumber("HeadingPID/Output", rotationSpeed);
    }

    @Override
    public void end(boolean interrupted) {
        warmUpShooterTimer.stop();
        warmUpShooterTimer.reset();
        waitSetPointTimer.stop();
        waitSetPointTimer.reset();
        pivotMoveTimer.stop();
        pivotMoveTimer.reset();

        shooterSubsystem.stopShooter();
        transferSubsystem.stopTransfer();
        intakeSubsystem.stopIntake();
    }
}