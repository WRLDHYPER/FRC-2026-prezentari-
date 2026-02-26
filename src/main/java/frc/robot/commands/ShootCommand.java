package frc.robot.commands;

import java.lang.reflect.Field;
import java.util.Map;

import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.networktables.GenericEntry;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.ShootCommandConstants;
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
    private double targetVelocity;
    private double targetHoodPos; 
    private double targetRotationSpeed;
    private Rotation2d targetHeading;
    private Field2d robotField = new Field2d();
    private Field2d hubField = new Field2d();
    
    private PIDController headingController 
    = new PIDController(ShootCommandConstants.kHeadingkP, ShootCommandConstants.kHeadingkI, ShootCommandConstants.kHeadingkD);
    // For PID live tunning
    ShuffleboardTab tab = Shuffleboard.getTab("Shooter");
    GenericEntry kPEntry = tab.add("Heading kP", ShootCommandConstants.kHeadingkP)
        .withWidget("Number Slider")
        .withProperties(Map.of("min", 0.0, "max", 10.0))
        .getEntry();
    GenericEntry kIEntry = tab.add("Heading kI", ShootCommandConstants.kHeadingkI)
        .withWidget("Number Slider")
        .withProperties(Map.of("min", 0.0, "max", 10.0))
        .getEntry();
    GenericEntry kDEntry = tab.add("Heading kD", ShootCommandConstants.kHeadingkD)
        .withWidget("Number Slider")
        .withProperties(Map.of("min", 0.0, "max", 10.0))
        .getEntry();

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
            hubPose = Constants.redHubPose;
        else hubPose = Constants.blueHubPose;

        headingController.enableContinuousInput(-Math.PI, Math.PI);
        headingController.setTolerance(Math.toRadians(1.5));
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
            
        // if (intakeUp)
        //     intakeSubsystem.pivotIntake(IntakeConstants.kIntakePos);
        // else
        //     intakeSubsystem.pivotIntake(IntakeConstants.kShakePos);
        // }

        // Get distance from hub and set shooter velocity & hood position
        distanceToHub = robotPose.getTranslation().getDistance(hubPose.getTranslation());
        targetVelocity = shooterSubsystem.calculateVelocity(distanceToHub);
        targetHoodPos = shooterSubsystem.calculateHoodPos(distanceToHub);

        // shooterSubsystem.setVelocity(targetVelocity);
        // shooterSubsystem.moveHood(targetHoodPos);

        // For live PID tunning
        headingController.setPID(
            kPEntry.getDouble(0.0),
            kIEntry.getDouble(0.0),
            kDEntry.getDouble(0.0)
        );

        // Lock heading to the hub
        deltaAngle = hubPose.getTranslation().minus(robotPose.getTranslation());
        targetHeading = deltaAngle.getAngle();
        targetRotationSpeed = headingController.calculate(robotPose.getRotation().getRadians(), targetHeading.getRadians());

        if (headingController.atSetpoint()) {
            targetRotationSpeed = 0;
        }

        driveSubsystem.setControl(
            drive.withVelocityX(0)
            .withVelocityY(0)
            .withRotationalRate(targetRotationSpeed)
        );

        // Debugging purposes
        robotField.setRobotPose(robotPose);
        hubField.setRobotPose(hubPose);

        SmartDashboard.putData("Robot Position", robotField);
        SmartDashboard.putData("Hub Position", hubField);
        SmartDashboard.putNumber("Target velocity", targetVelocity);
        SmartDashboard.putNumber("Target hood pos", targetHoodPos);
        SmartDashboard.putNumber("Distance to hub", distanceToHub);
        SmartDashboard.putNumber("Angle to hub", targetHeading.getDegrees() - robotPose.getRotation().getDegrees());
        SmartDashboard.putNumber("Target Rotation Speed (rads)", targetRotationSpeed);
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