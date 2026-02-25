package frc.robot.commands;

import java.lang.reflect.Field;

import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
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

    // All distances are in meters, all angles are in radians
    private Pose2d robotPose;
    private Pose2d hubPose;
    private Translation2d deltaAngle;
    private Rotation2d angleToHub;
    private double distanceToHub;
    private double targetVelocity;
    private double targetHoodPos; 
    private double targetRotationSpeed;
    private Field2d robotField = new Field2d();
    private Field2d hubField = new Field2d();
    

    private PIDController headingController = new PIDController(1, 0, 0);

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

        // Lock heading to the hub
        deltaAngle = hubPose.getTranslation().minus(robotPose.getTranslation()); // Angle between the centers of the robot and hub
        angleToHub = deltaAngle.getAngle().minus(robotPose.getRotation()); // Subtract robot angle from delta to get a target heading for PID
        targetRotationSpeed = headingController.calculate(robotPose.getRotation().getRadians(), angleToHub.getRadians());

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
        SmartDashboard.putNumber("Angle to hub", angleToHub.getDegrees());
        SmartDashboard.putNumber("Target Rotation Speed (rad/s)", targetRotationSpeed);
        SmartDashboard.updateValues();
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
