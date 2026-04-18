package frc.robot.commands;

import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.HeadingPIDConstants;
import frc.robot.Constants.TransferConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.ShooterSubsystem;
import frc.robot.subsystems.TransferSubsystem;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

public class ShootCommand extends Command {

    private ShooterSubsystem shooterSubsystem;
    private TransferSubsystem transferSubsystem;
    private IntakeSubsystem intakeSubsystem;
    private CommandSwerveDrivetrain driveSubsystem;

    private SwerveRequest.RobotCentric drive
        = new SwerveRequest.RobotCentric().withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    private DoubleSupplier velocityX;
    private DoubleSupplier velocityY;
    private double xLimiter = 0.5;
    private double yLimiter = 0.5;

    // hubPose supplied externally — alliance resolved once by RobotContainer, never blocks here
    private Supplier<Pose2d> hubPoseSupplier;
    private Pose2d hubPose;

    private double targetVoltage;
    private double targetHoodPos;
    private Rotation2d targetHeading;

    private Timer warmUpShooterTimer = new Timer();
    private Timer waitSetPointTimer = new Timer();
    private Timer pivotMoveTimer = new Timer();
    private double timeToWarmUp = 0.5;
    private double timeToWaitSetPoint = 1.0;
    private double timeToFirstPivot = 4.0;
    private double timeToSecondPivot = 6.0;

    // FIX: State flags to guard motor-write calls so they only fire on state *change*
    // rather than being sent to motor controllers on every 50 Hz loop tick.
    private boolean wasShootingLastTick = false;
    private boolean firstPivotDone = false;
    private boolean secondPivotDone = false;

    // Constructed in constructor body, not at field-init time
    private ProfiledPIDController headingController;

    public ShootCommand(ShooterSubsystem shooterSubsystem, TransferSubsystem transferSubsystem,
        IntakeSubsystem intakeSubsystem, CommandSwerveDrivetrain driveSubsystem,
        DoubleSupplier velocityX, DoubleSupplier velocityY,
        Supplier<Pose2d> hubPoseSupplier) {
        this.shooterSubsystem = shooterSubsystem;
        this.transferSubsystem = transferSubsystem;
        this.intakeSubsystem = intakeSubsystem;
        this.driveSubsystem = driveSubsystem;
        this.velocityX = velocityX;
        this.velocityY = velocityY;
        this.hubPoseSupplier = hubPoseSupplier;

        this.headingController = new ProfiledPIDController(
            HeadingPIDConstants.kP, HeadingPIDConstants.kI, HeadingPIDConstants.kD,
            new TrapezoidProfile.Constraints(
                HeadingPIDConstants.kMaxAngularVelocity,
                HeadingPIDConstants.kMaxAngularAcceleration
            )
        );

        // FIX: Configure PID properties here once, not inside initialize() on every run.
        // enableContinuousInput and setTolerance don't change between runs.
        headingController.enableContinuousInput(-Math.PI, Math.PI);
        headingController.setTolerance(Math.toRadians(1.25));

        addRequirements(shooterSubsystem, transferSubsystem, intakeSubsystem, driveSubsystem);
    }

    @Override
    public void initialize() {
        hubPose = hubPoseSupplier.get();

        // Cache drivetrain state once — avoids repeated CAN reads
        var state = driveSubsystem.getState();

        // Only reset the controller state (position + velocity), not config
        headingController.reset(
            state.Pose.getRotation().getRadians(),
            state.Speeds.omegaRadiansPerSecond
        );

        warmUpShooterTimer.restart();
        waitSetPointTimer.restart();
        pivotMoveTimer.restart();

        // FIX: Reset state-change flags on every new run
        wasShootingLastTick = false;
        firstPivotDone = false;
        secondPivotDone = false;

        intakeSubsystem.stopIntake();
    }

    @Override
    public void execute() {
        // Cache state once per loop — avoids repeated blocking CAN reads
        var state = driveSubsystem.getState();
        Pose2d robotPose = state.Pose;

        // Distance-based shooter targeting
        double distanceToHub = robotPose.getTranslation().getDistance(hubPose.getTranslation());
        targetVoltage = shooterSubsystem.calculateShotVoltage(distanceToHub);
        targetHoodPos = shooterSubsystem.calculateHoodPos(distanceToHub);
        shooterSubsystem.setVoltage(targetVoltage);
        shooterSubsystem.moveHood(targetHoodPos);

        // Heading lock to hub
        Translation2d deltaAngle = hubPose.getTranslation().minus(robotPose.getTranslation());
        targetHeading = deltaAngle.getAngle();
        double rotationSpeed = MathUtil.clamp(
            headingController.calculate(robotPose.getRotation().getRadians(), targetHeading.getRadians()),
            -HeadingPIDConstants.kMaxAngularVelocity, HeadingPIDConstants.kMaxAngularVelocity
        );

        boolean shooterWarmedUp = warmUpShooterTimer.hasElapsed(timeToWarmUp);
        // waitSetPointTimer fallback: fire if heading takes too long to settle
        boolean headingReady = headingController.atSetpoint() || waitSetPointTimer.hasElapsed(timeToWaitSetPoint);
        boolean isShooting = shooterWarmedUp && headingReady;

        // FIX: Only call runTransfer/stopTransfer on the tick the state changes,
        // not on every loop. Motor controller CAN writes are not free at 50 Hz.
        if (isShooting && !wasShootingLastTick) {
            transferSubsystem.runTransfer(TransferConstants.kSpindexerSpeed, TransferConstants.kFeederSpeed);
        } else if (!isShooting && wasShootingLastTick) {
            transferSubsystem.stopTransfer();
        }
        wasShootingLastTick = isShooting;

        // Always allow driver translation — heading is locked to hub
        driveSubsystem.setControl(
            drive.withVelocityX(velocityX.getAsDouble() * xLimiter)
                .withVelocityY(velocityY.getAsDouble() * yLimiter)
                .withRotationalRate(rotationSpeed)
        );

        // FIX: Pivot moves guarded by flags — only issue the motor command once
        // per transition, not on every loop tick after the timer elapses.
        if (!firstPivotDone && pivotMoveTimer.hasElapsed(timeToFirstPivot)) {
           // intakeSubsystem.pivotIntake(IntakeConstants.kFirstRetractPos);
            firstPivotDone = true;
        }

        if (!secondPivotDone && pivotMoveTimer.hasElapsed(timeToSecondPivot)) {
          //  intakeSubsystem.pivotIntake(IntakeConstants.kSecondRetractPos);
            transferSubsystem.runSpindexer(TransferConstants.kFinalSpindexerSpeed);
            intakeSubsystem.runIntake(IntakeConstants.kCollectSpeed);
            secondPivotDone = true;
        }

        // SmartDashboard.putBoolean("ShootCommand/ShooterWarmedUp", shooterWarmedUp);
        // SmartDashboard.putBoolean("ShootCommand/HeadingAtSetpoint", headingReady);
        // SmartDashboard.putBoolean("ShootCommand/IsShooting", isShooting);
        // SmartDashboard.putNumber("ShootCommand/Target voltage", targetVoltage);
        // SmartDashboard.putNumber("ShootCommand/Target hood pos", targetHoodPos);
        // SmartDashboard.putNumber("ShootCommand/Distance to hub", distanceToHub);
        // SmartDashboard.putNumber("ShootCommand/Angle to hub", Math.toDegrees(headingController.getPositionError()));
        // For PID tuning
        // SmartDashboard.putNumber("HeadingPID/Setpoint", targetHeading.getRadians());
        // SmartDashboard.putNumber("HeadingPID/Measurement", robotPose.getRotation().getRadians());
        // SmartDashboard.putNumber("HeadingPID/Error", headingController.getPositionError());
        // SmartDashboard.putNumber("HeadingPID/Output", rotationSpeed);
    }

    @Override
    public void end(boolean interrupted) {
        warmUpShooterTimer.stop();
        warmUpShooterTimer.reset();
        waitSetPointTimer.stop();
        waitSetPointTimer.reset();
        pivotMoveTimer.stop();
        pivotMoveTimer.reset();

        intakeSubsystem.stopIntake();
        transferSubsystem.stopTransfer();
        shooterSubsystem.idleShooter();
    }
}