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
    private Pose2d hubPose;
    private double targetVoltage;
    private double targetHoodPos;
    private double targetRotationSpeed;
    private Rotation2d targetHeading;
    private double xSpeedLimiter = 0.5;
    private double ySpeedLimiter = 0.5;
    private DoubleSupplier xSpeed, ySpeed;

    private Timer warmUpShooterTimer = new Timer();
    /**
     * Started only after the shooter has warmed up, not at command init.
     * This ensures the alignment timeout doesn't expire before warmup is even done,
     * which would cause the robot to always fire by timeout rather than by heading alignment.
     */
    private Timer waitSetPointTimer = new Timer();
    private boolean waitSetPointTimerStarted = false;

    private Timer pivotMoveTimer = new Timer();
    private double timeToWarmUp = 1.0;
    private double timeToWaitSetPoint = 1.0;
    private double timeToFirstPivot = 3.0;
    private double timeToSecondPivot = 5.0;

    private PIDController headingController
        = new PIDController(HeadingPIDConstants.kP, HeadingPIDConstants.kI, HeadingPIDConstants.kD);

    // For live PID tuning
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
        headingController.setTolerance(Math.toRadians(1));

        warmUpShooterTimer.restart();
        pivotMoveTimer.restart();
        intakeSubsystem.stopIntake();
    }

    @Override
    public void execute() {
        // For live PID tuning
        // tunableHeading.updateController(headingController);

        if (pivotMoveTimer.hasElapsed(timeToFirstPivot))
            intakeSubsystem.pivotIntake(IntakeConstants.kFirstRetractPos);

        if (pivotMoveTimer.hasElapsed(timeToSecondPivot)) {
            intakeSubsystem.pivotIntake(IntakeConstants.kSecondRetractPos);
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
        targetRotationSpeed = MathUtil.clamp(
            headingController.calculate(robotPose.getRotation().getRadians(), targetHeading.getRadians()),
            -7.0, 7.0
        );

        if (warmUpShooterTimer.hasElapsed(timeToWarmUp)) {
            if (!waitSetPointTimerStarted) {
                waitSetPointTimer.restart();
                waitSetPointTimerStarted = true;
            }

            if (headingController.atSetpoint() || waitSetPointTimer.hasElapsed(timeToWaitSetPoint)) {
                transferSubsystem.runTransfer(TransferConstants.kSpindexerSpeed, TransferConstants.kFeederSpeed);
            }
        }

        driveSubsystem.setControl(
            drive.withVelocityX(xSpeed.getAsDouble() * xSpeedLimiter)
                .withVelocityY(ySpeed.getAsDouble() * ySpeedLimiter)
                .withRotationalRate(targetRotationSpeed)
        );

        SmartDashboard.putNumber("ShootCommand/Target voltage", targetVoltage);
        SmartDashboard.putNumber("ShootCommand/Target hood pos", targetHoodPos);
        SmartDashboard.putNumber("ShootCommand/Distance to hub", distanceToHub);
        SmartDashboard.putNumber("ShootCommand/Angle to hub", Math.toDegrees(headingController.getPositionError()));
        SmartDashboard.putBoolean("ShootCommand/ShooterWarmedUp", warmUpShooterTimer.hasElapsed(timeToWarmUp));
        SmartDashboard.putBoolean("ShootCommand/HeadingAtSetpoint", headingController.atSetpoint());
        SmartDashboard.putNumber("ShootCommand/WaitSetpointTimeRemaining",
            waitSetPointTimerStarted ? Math.max(0, timeToWaitSetPoint - waitSetPointTimer.get()) : timeToWaitSetPoint);
        // For live PID tuning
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
        waitSetPointTimerStarted = false;
        pivotMoveTimer.stop();
        pivotMoveTimer.reset();

        shooterSubsystem.stopShooter();
        transferSubsystem.stopTransfer();
    }
}