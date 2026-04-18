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
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import frc.robot.Constants.HeadingLockConstants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Constants.ClimbConstants;
import frc.robot.commands.ShootCommand;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.ClimbSubsystem;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.ShooterSubsystem;
import frc.robot.subsystems.TransferSubsystem;

public class RobotContainer {
    private double MaxSpeed = 0.6* TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
    private double MaxAngularRate = 0.60* RotationsPerSecond.of(1).in(RadiansPerSecond);

    public final CommandPS5Controller driver = new CommandPS5Controller(0);

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
    public final IntakeSubsystem intakeSubsystem = new IntakeSubsystem();
    public final TransferSubsystem transferSubsystem = new TransferSubsystem();
    public final ShooterSubsystem shooterSubsystem = new ShooterSubsystem();
    public final ClimbSubsystem climbSubsystem = new ClimbSubsystem();

    // hubPose is resolved once when the robot is enabled, not inside ShootCommand.initialize().
    // DriverStation.getAlliance() can block for several seconds if the DS connection isn't ready.
    // We resolve it here via a RobotModeTriggers listener,
    // and cache it so ShootCommand just reads the already-resolved value instantly.
    private Pose2d cachedHubPose = Constants.kBlueHubPose; // safe default until DS connects

    private final ShootCommand shootCommand = new ShootCommand(
        shooterSubsystem, transferSubsystem, intakeSubsystem, drivetrain,
        () -> -driver.getLeftY(), () -> -driver.getLeftX(),
        () -> cachedHubPose   // <-- Supplier: ShootCommand reads this, never calls getAlliance() itself
    );

    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
        .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1)
        .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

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
        // Resolve alliance and cache hubPose as soon as the robot is enabled.
        // This runs in a trigger callback (not in the robot loop), so getAlliance()
        // blocking here cannot cause a loop overrun in ShootCommand.
        RobotModeTriggers.teleop().or(RobotModeTriggers.autonomous()).onTrue(
            new InstantCommand(() -> {
                var alliance = DriverStation.getAlliance();
                cachedHubPose = (alliance.isPresent() && alliance.get() == DriverStation.Alliance.Red)
                    ? Constants.kRedHubPose
                    : Constants.kBlueHubPose;
            }).ignoringDisable(true)
        );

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

        new EventTrigger("RestartIntake").onTrue(
            new InstantCommand(() -> intakeSubsystem.runIntake(IntakeConstants.kCollectSpeed))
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
                drivetrain, () -> 0, () -> 0,
                () -> cachedHubPose)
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

        // Unstuck shooter
        driver.square().onTrue(
            Commands.sequence(
                new InstantCommand(() -> shooterSubsystem.setVoltage(ShooterConstants.kIdleVoltage)),
                new InstantCommand(() -> transferSubsystem.runFeeder(-1.0)),
                new InstantCommand(() -> transferSubsystem.runSpindexer(-0.8)),
                new WaitCommand(2.0),
                new InstantCommand(() -> transferSubsystem.stopTransfer())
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

        // Deploy climb and stow intake
        driver.povUp().onTrue(
            Commands.sequence(
                new InstantCommand(() -> intakeSubsystem.pivotIntake(IntakeConstants.kStowedPos)),
                new InstantCommand(() -> climbSubsystem.moveClimb(ClimbConstants.kDeployPos))
            )
        );

        // Endgame climb
        driver.povDown().onTrue(new InstantCommand(() -> climbSubsystem.moveClimb(ClimbConstants.kClimbEndPos)));

        // Stow climb (for practice matches)
        driver.PS().onTrue(new InstantCommand(() -> climbSubsystem.moveClimb(ClimbConstants.kHomePos)));
    }

    public Command getAutonomousCommand() {
        return autoChooser.getSelected();
    }
}