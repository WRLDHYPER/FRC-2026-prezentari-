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
    private SwerveRequest.SwerveDriveBrake xLock = new SwerveRequest.SwerveDriveBrake();

    // Launch zone X boundaries (meters)
    private static final double kLaunchZoneMaxX = 4.5;
    private static final double kLaunchZoneMinX = 12.0;

    // Pass target spots (blue alliance); Y threshold selects which spot to use
    private static final double kPassSpotYThreshold = 4.0;
    private static final Translation2d kBluePassSpotLow  = new Translation2d(1.5, 2.0);
    private static final Translation2d kBluePassSpotHigh = new Translation2d(1.5, 6.0);

    // All distances in meters, angles in radians
    // Unified target: set to hub or pass spot in initialize(), execute() is unaware of which
    private Translation2d target;
    private double targetVoltage;
    private double targetHoodPos;
    private Rotation2d targetHeading;

    private Timer warmUpShooterTimer  = new Timer();
    private Timer waitSetPointTimer   = new Timer();
    private Timer pivotMoveTimer      = new Timer();
    private double timeToWarmUp       = 0.75;
    private double timeToWaitSetPoint = 1.25;
    private double timeToFirstPivot   = 6.0;
    private double timeToSecondPivot  = 10.0;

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
        var allianceOpt = DriverStation.getAlliance();
        boolean isRed = allianceOpt.isPresent() && allianceOpt.get() == DriverStation.Alliance.Red;

        Pose2d robotPose = driveSubsystem.getState().Pose;
        double robotX    = robotPose.getTranslation().getX();
        double robotY    = robotPose.getTranslation().getY();

        boolean isInLaunchZone = (robotX < kLaunchZoneMaxX) || (robotX > kLaunchZoneMinX);

        if (isInLaunchZone) {
            // Aim at the hub for a normal shot
            target = isRed ? Constants.kRedHubPose.getTranslation() : Constants.kBlueHubPose.getTranslation();
        } else {
            // Outside launch zone: pass the ball to a spot in our launch zone instead.
            // Red spots are the field-length mirror of the blue spots.
            Translation2d passSpotLow  = isRed
                ? new Translation2d(Constants.kFieldLength - kBluePassSpotLow.getX(),  kBluePassSpotLow.getY())
                : kBluePassSpotLow;
            Translation2d passSpotHigh = isRed
                ? new Translation2d(Constants.kFieldLength - kBluePassSpotHigh.getX(), kBluePassSpotHigh.getY())
                : kBluePassSpotHigh;

            target = (robotY < kPassSpotYThreshold) ? passSpotLow : passSpotHigh;
        }

        headingController.enableContinuousInput(-Math.PI, Math.PI);
        headingController.setTolerance(Math.toRadians(1.25));
        headingController.reset(robotPose.getRotation().getRadians());

        warmUpShooterTimer.restart();
        waitSetPointTimer.restart();
        pivotMoveTimer.restart();
        intakeSubsystem.stopIntake();
    }

    @Override
    public void execute() {
        if (pivotMoveTimer.hasElapsed(timeToFirstPivot)) {
            intakeSubsystem.pivotIntake(IntakeConstants.kFirstRetractPos);
        }

        if (pivotMoveTimer.hasElapsed(timeToSecondPivot)) {
            intakeSubsystem.pivotIntake(IntakeConstants.kSecondRetractPos);
            intakeSubsystem.runIntake(IntakeConstants.kCollectSpeed);
        }

        Pose2d robotPose = driveSubsystem.getState().Pose;

        double distanceToTarget = robotPose.getTranslation().getDistance(target);
        targetVoltage = shooterSubsystem.calculateShotVoltage(distanceToTarget);
        targetHoodPos = shooterSubsystem.calculateHoodPos(distanceToTarget);
        shooterSubsystem.setVoltage(targetVoltage);
        shooterSubsystem.moveHood(targetHoodPos);

        Translation2d deltaAngle = target.minus(robotPose.getTranslation());
        targetHeading = deltaAngle.getAngle();
        double rotationSpeed = MathUtil.clamp(
            headingController.calculate(robotPose.getRotation().getRadians(), targetHeading.getRadians()),
            -HeadingPIDConstants.kMaxAngularVelocity, HeadingPIDConstants.kMaxAngularVelocity
        );

        boolean shooterWarmedUp = warmUpShooterTimer.hasElapsed(timeToWarmUp);
        boolean headingReady    = headingController.atSetpoint() || waitSetPointTimer.hasElapsed(timeToWaitSetPoint);
        boolean isShooting      = shooterWarmedUp && headingReady;

        if (isShooting) {
            driveSubsystem.setControl(xLock);
            transferSubsystem.runTransfer(TransferConstants.kSpindexerSpeed, TransferConstants.kFeederSpeed);
        } else {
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
        SmartDashboard.putNumber("ShootCommand/Distance to target", distanceToTarget);
        SmartDashboard.putNumber("ShootCommand/Angle to target", Math.toDegrees(headingController.getPositionError()));
    }

    @Override
    public void end(boolean interrupted) {
        warmUpShooterTimer.stop();
        warmUpShooterTimer.reset();
        waitSetPointTimer.stop();
        waitSetPointTimer.reset();
        pivotMoveTimer.stop();
        pivotMoveTimer.reset();

        shooterSubsystem.idleShooter();
        intakeSubsystem.stopIntake();
        transferSubsystem.stopTransfer();
    }
}