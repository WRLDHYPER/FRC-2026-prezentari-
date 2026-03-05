package frc.robot;

import static edu.wpi.first.units.Units.*;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.FollowPathCommand;
import com.pathplanner.lib.events.EventTrigger;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.util.HubShiftUtil;
import frc.robot.Constants.HeadingLockConstants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.ClimbConstants;
import frc.robot.commands.ShootCommand;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.ClimbSubsystem;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.ShooterSubsystem;
import frc.robot.subsystems.TransferSubsystem;

public class RobotContainer {
    private double MaxSpeed = 0.95 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
    private double MaxAngularRate = RotationsPerSecond.of(1).in(RadiansPerSecond);

    private final CommandPS5Controller driver = new CommandPS5Controller(0);
    // private final CommandPS5Controller operator = new CommandPS5Controller(1);

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
    public final IntakeSubsystem intakeSubsystem = new IntakeSubsystem();
    public final TransferSubsystem transferSubsystem = new TransferSubsystem();
    public final ShooterSubsystem shooterSubsystem = new ShooterSubsystem();
    public final ClimbSubsystem climbSubsystem = new ClimbSubsystem();
    private final ShootCommand shootCommand
        = new ShootCommand(shooterSubsystem, transferSubsystem, intakeSubsystem, drivetrain);

    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
        .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
        .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
    // Heading lock: separate request with no rotational deadband so the PID can make small corrections
    private final SwerveRequest.FieldCentric headingLockDrive = new SwerveRequest.FieldCentric()
        .withDeadband(MaxSpeed * 0.1)
        .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
    private final PIDController headingLockPID = new PIDController(
        HeadingLockConstants.kP, HeadingLockConstants.kI, HeadingLockConstants.kD);
    { headingLockPID.enableContinuousInput(-Math.PI, Math.PI); }

    private double headingLockTarget = 0;

    private final Telemetry logger = new Telemetry(MaxSpeed);

    private final SendableChooser<Command> autoChooser;

    public RobotContainer() {
        // ---- For PathPlanner autonomous routines ----
        NamedCommands.registerCommand("StartAndExtendIntakeCommand", 
            Commands.sequence(
                new InstantCommand(() -> intakeSubsystem.pivotIntake(IntakeConstants.kIntakePos)),
                new WaitCommand(IntakeConstants.kIntakeStartTime),
                new InstantCommand(() -> intakeSubsystem.runIntake(IntakeConstants.kCollectSpeed))
            )
        );

        new EventTrigger("StartAndExtendIntakeTrigger").onTrue(
            Commands.sequence(
                new InstantCommand(() -> intakeSubsystem.pivotIntake(IntakeConstants.kIntakePos)),
                new WaitCommand(IntakeConstants.kIntakeStartTime),
                new InstantCommand(() -> intakeSubsystem.runIntake(IntakeConstants.kCollectSpeed))
            )
        );

        NamedCommands.registerCommand("StopAndStowIntakeCommand",
            Commands.sequence(
                new InstantCommand(() -> intakeSubsystem.stopIntake()),
                new InstantCommand(() -> intakeSubsystem.pivotIntake(IntakeConstants.kStowedPos))
            )
        );

        NamedCommands.registerCommand("StopIntakeCommand",
            new InstantCommand(() -> intakeSubsystem.stopIntake()) 
        );

        NamedCommands.registerCommand("ShootCommand",
            new ShootCommand(shooterSubsystem, transferSubsystem, intakeSubsystem,
            drivetrain)
        );

        NamedCommands.registerCommand("DeployClimbCommand",
            new InstantCommand(() -> climbSubsystem.moveClimb(ClimbConstants.kDeployPos))
        );

        NamedCommands.registerCommand("ClimbAutoCommand",
            new InstantCommand(() -> climbSubsystem.moveClimb(ClimbConstants.kClimAutoPos))
        );

        autoChooser = AutoBuilder.buildAutoChooser("No Auto");
        SmartDashboard.putData("Auto Mode", autoChooser);

        configureBindings();

        // Warmup PathPlanner to avoid Java pauses
        FollowPathCommand.warmupCommand().schedule();
    }

    private void configureBindings() {
        drivetrain.setDefaultCommand(
            drivetrain.applyRequest(() ->
                drive.withVelocityX(-driver.getLeftY() * MaxSpeed)
                    .withVelocityY(-driver.getLeftX() * MaxSpeed) 
                    .withRotationalRate(-driver.getRightX() * MaxAngularRate)
            )
        );

        // Idle while robot is disabled to ensure neutral mode configuration is applied
        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );

        drivetrain.registerTelemetry(logger::telemeterize);

        // ---- Driver bindings ----
        // Start and extend intake
        driver.cross().onTrue(
            Commands.sequence(
                new InstantCommand(() -> intakeSubsystem.pivotIntake(IntakeConstants.kIntakePos)),
                new WaitCommand(IntakeConstants.kIntakeStartTime),
                new InstantCommand(() -> intakeSubsystem.runIntake(IntakeConstants.kCollectSpeed))
            )
        );

        // Stop intake
        driver.circle().onTrue(new InstantCommand(() -> intakeSubsystem.stopIntake()));
        
        // Stop and stow intake
        driver.triangle().onTrue(
            Commands.sequence(
                new InstantCommand(() -> intakeSubsystem.stopIntake()),
                new InstantCommand(() -> intakeSubsystem.pivotIntake(IntakeConstants.kStowedPos))
            )
        );

        // Automated shooting command
        driver.L1().whileTrue(shootCommand);

        // Drive with heading lock (hold R1) — snaps to 0° or 180° based on current heading
        driver.R1().whileTrue(
            Commands.startRun(
                () -> {
                    Rotation2d current = drivetrain.getState().Pose.getRotation();
                    double distTo0   = Math.abs(current.minus(Rotation2d.fromDegrees(  0)).getDegrees());
                    double distTo180 = Math.abs(current.minus(Rotation2d.fromDegrees(180)).getDegrees());
                    headingLockTarget = distTo0 <= distTo180 ? 0 : 180;
                },
                () -> drivetrain.setControl(
                    headingLockDrive
                        .withVelocityX(-driver.getLeftY() * MaxSpeed)
                        .withVelocityY(-driver.getLeftX() * MaxSpeed)
                        .withRotationalRate(MathUtil.clamp(
                            headingLockPID.calculate(
                                drivetrain.getState().Pose.getRotation().getRadians(),
                                Math.toRadians(headingLockTarget)
                            ),
                            -MaxAngularRate, MaxAngularRate
                        ))
                ),
                drivetrain
            )
        );

        // Reset hood position
        driver.create().onTrue(new InstantCommand(() -> shooterSubsystem.resetHoodPos()));

        // Reset field centric
        driver.options().onTrue(drivetrain.runOnce(() -> drivetrain.seedFieldCentric()));

        // Deploy climb
        driver.povUp().onTrue(new InstantCommand(() -> climbSubsystem.moveClimb(ClimbConstants.kDeployPos)));

        // Endgame climb
        driver.povDown().onTrue(new InstantCommand(() -> climbSubsystem.moveClimb(ClimbConstants.kClimbEndPos)));

        // Stow climb
        driver.PS().onTrue(new InstantCommand(() -> climbSubsystem.moveClimb(ClimbConstants.kHomePos)));

        // Rumble 5 seconds before the next active hub shift
        new Trigger(() -> {
            double secs = HubShiftUtil.getInstance().getSecondsUntilNextActiveShift();
            return secs > 0 && secs <= HubShiftUtil.RUMBLE_WARNING_SECS;
        }).whileTrue(Commands.runEnd(
            () -> driver.getHID().setRumble(RumbleType.kBothRumble, 1.0),
            () -> driver.getHID().setRumble(RumbleType.kBothRumble, 0.0)
        ));

        // ---- Operator bindings ----
    }

    public Command getAutonomousCommand() {
        return autoChooser.getSelected();
    }
}