package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.events.EventTrigger;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.ShootCommand;
import frc.robot.commands.StaticShootCommand;
import frc.robot.constants.Constants;
import frc.robot.constants.IntakeConstants;
import frc.robot.constants.VisionConstants;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.GyroIOSim;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import frc.robot.subsystems.feeder.Feeder;
import frc.robot.subsystems.feeder.FeederIO;
import frc.robot.subsystems.feeder.FeederIOSim;
import frc.robot.subsystems.feeder.FeederIOTalonFX;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.hood.HoodIO;
import frc.robot.subsystems.hood.HoodIOSim;
import frc.robot.subsystems.hood.HoodIOTalonFX;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIO;
import frc.robot.subsystems.intake.IntakeIOSim;
import frc.robot.subsystems.intake.IntakeIOTalonFX;
import frc.robot.subsystems.rollerfloor.RollerFloor;
import frc.robot.subsystems.rollerfloor.RollerFloorIO;
import frc.robot.subsystems.rollerfloor.RollerFloorIOSim;
import frc.robot.subsystems.rollerfloor.RollerFloorIOTalonFX;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.shooter.ShooterIO;
import frc.robot.subsystems.shooter.ShooterIOSim;
import frc.robot.subsystems.shooter.ShooterIOTalonFX;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIOLimelight;
import frc.robot.subsystems.vision.VisionIOSim;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.Arena2026Rebuilt;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

public class RobotContainer {
  // Subsystems
  private final Drive drive;
  private final Intake intake;
  private final RollerFloor rollerFloor;
  private final Feeder feeder;
  private final Shooter shooter;
  private final Hood hood;
  private final Vision vision;

  // maple-sim drivetrain (non-null only in SIM mode)
  private SwerveDriveSimulation driveSimulation = null;

  // Tracks how far the hopper has extended (0.0 = retracted, 1.0 = fully out).
  // This only increases, so the hopper stays extended after the first deployment.
  private double hopperExtendProgress = 0.0;

  // Pre-allocated so we don't create new Pose3d arrays every loop.
  private static final Pose3d[] ZEROED_COMPONENT_POSES = {new Pose3d(), new Pose3d(), new Pose3d()};
  private final Pose3d[] finalComponentPoses = new Pose3d[3];

  // Stored so Vision can check if a ShootCommand or StaticShootCommand is running.
  private ShootCommand shootCommand = null;
  private StaticShootCommand staticShootCmd2m = null;
  private StaticShootCommand staticShootCmd35m = null;

  // Controller
  private final CommandPS5Controller controller = new CommandPS5Controller(0);

  // Dashboard inputs
  private final LoggedDashboardChooser<Command> autoChooser;

  public RobotContainer() {
    switch (Constants.currentMode) {
      case REAL:
        // Real robot, instantiate hardware IO implementations
        drive =
            new Drive(
                new GyroIOPigeon2(),
                new ModuleIOTalonFX(TunerConstants.FrontLeft),
                new ModuleIOTalonFX(TunerConstants.FrontRight),
                new ModuleIOTalonFX(TunerConstants.BackLeft),
                new ModuleIOTalonFX(TunerConstants.BackRight),
                pose -> {});
        intake = new Intake(new IntakeIOTalonFX());
        rollerFloor = new RollerFloor(new RollerFloorIOTalonFX());
        feeder = new Feeder(new FeederIOTalonFX());
        shooter = new Shooter(new ShooterIOTalonFX());
        hood = new Hood(new HoodIOTalonFX());
        vision =
            new Vision(
                drive,
                () ->
                    (shootCommand != null && shootCommand.isScheduled())
                        || (staticShootCmd2m != null && staticShootCmd2m.isScheduled())
                        || (staticShootCmd35m != null && staticShootCmd35m.isScheduled()),
                cameraTransforms(),
                new VisionIOLimelight("limelight-left"),
                new VisionIOLimelight("limelight-right"),
                new VisionIOLimelight("limelight-back"));
        break;

      case SIM:
        // Register the 2026 REBUILT arena (must happen before any getInstance() call)
        SimulatedArena.overrideInstance(new Arena2026Rebuilt(false));
        // Create maple-sim physics world for swerve
        driveSimulation =
            new SwerveDriveSimulation(
                Drive.getMapleSimConfig(), new Pose2d(3, 3, new Rotation2d()));
        SimulatedArena.getInstance().addDriveTrainSimulation(driveSimulation);
        drive =
            new Drive(
                new GyroIOSim(driveSimulation.getGyroSimulation()),
                new ModuleIOSim(driveSimulation.getModules()[0]),
                new ModuleIOSim(driveSimulation.getModules()[1]),
                new ModuleIOSim(driveSimulation.getModules()[2]),
                new ModuleIOSim(driveSimulation.getModules()[3]),
                driveSimulation::setSimulationWorldPose);
        // Match odometry to the spawn pose since it defaults to (0,0,0)
        drive.setPose(new Pose2d(3, 3, new Rotation2d()));
        IntakeIOSim intakeIOSim = new IntakeIOSim(driveSimulation);
        intake = new Intake(intakeIOSim);
        rollerFloor = new RollerFloor(new RollerFloorIOSim());
        feeder = new Feeder(new FeederIOSim());
        shooter =
            new Shooter(
                new ShooterIOSim(
                    driveSimulation::getSimulatedDriveTrainPose,
                    intakeIOSim::getRobotFuelCount,
                    intakeIOSim::consumeGamePieces));
        hood = new Hood(new HoodIOSim());
        vision =
            new Vision(
                drive,
                () ->
                    (shootCommand != null && shootCommand.isScheduled())
                        || (staticShootCmd2m != null && staticShootCmd2m.isScheduled())
                        || (staticShootCmd35m != null && staticShootCmd35m.isScheduled()),
                cameraTransforms(),
                new VisionIOSim(
                    driveSimulation::getSimulatedDriveTrainPose,
                    VisionConstants.ROBOT_TO_LIMELIGHT_LEFT),
                new VisionIOSim(
                    driveSimulation::getSimulatedDriveTrainPose,
                    VisionConstants.ROBOT_TO_LIMELIGHT_RIGHT),
                new VisionIOSim(
                    driveSimulation::getSimulatedDriveTrainPose,
                    VisionConstants.ROBOT_TO_LIMELIGHT_BACK));
        break;

      default:
        // Replayed robot, disable IO implementations
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                pose -> {});
        intake = new Intake(new IntakeIO() {});
        rollerFloor = new RollerFloor(new RollerFloorIO() {});
        feeder = new Feeder(new FeederIO() {});
        shooter = new Shooter(new ShooterIO() {});
        hood = new Hood(new HoodIO() {});
        vision = new Vision(drive, new VisionIO() {}, new VisionIO() {}, new VisionIO() {});
        break;
    }

    // Register PathPlanner named commands
    NamedCommands.registerCommand(
        "ShootCommand1s",
        new ShootCommand(drive, shooter, hood, feeder, rollerFloor, intake, true).withTimeout(1.0));

    NamedCommands.registerCommand(
        "ShootCommand2s",
        new ShootCommand(drive, shooter, hood, feeder, rollerFloor, intake, true).withTimeout(2.0));

    NamedCommands.registerCommand(
        "ShootCommand3.5s",
        new ShootCommand(drive, shooter, hood, feeder, rollerFloor, intake, true).withTimeout(3.5));

    NamedCommands.registerCommand(
        "ShootCommand5s",
        new ShootCommand(drive, shooter, hood, feeder, rollerFloor, intake, true).withTimeout(5.0));

    NamedCommands.registerCommand(
        "NoLockShootCommand3s",
        new ShootCommand(drive, shooter, hood, feeder, rollerFloor, intake, true, false)
            .withTimeout(3.0));

    new EventTrigger("DeployIntakeTrigger").onTrue(Commands.runOnce(intake::deploy));
    new EventTrigger("PartialStowIntakeTrigger").onTrue(Commands.runOnce(intake::partialStow));

    // Set up auto routines
    autoChooser =
        new LoggedDashboardChooser<>("Auto Choices", AutoBuilder.buildAutoChooser("None"));

    configureButtonBindings();
  }

  private void configureButtonBindings() {
    // Default command, normal field-relative drive
    drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            drive,
            () -> -controller.getLeftY(),
            () -> -controller.getLeftX(),
            () -> -controller.getRightX() * 0.8));

    // Heading lock to nearest cardinal parallel to field walls (0 or 180 degrees), XY still active
    controller
        .R1()
        .whileTrue(
            DriveCommands.joystickDriveAtAngle(
                drive,
                () -> -controller.getLeftY(),
                () -> -controller.getLeftX(),
                () -> {
                  double cur = drive.getRotation().getRadians();
                  double distTo0 = Math.abs(MathUtil.angleModulus(cur));
                  double distTo180 = Math.abs(MathUtil.angleModulus(cur - Math.PI));
                  return distTo0 <= distTo180 ? Rotation2d.kZero : new Rotation2d(Math.PI);
                }));

    // Intake controls
    // Deploy intake and start roller
    controller.cross().onTrue(Commands.runOnce(intake::deploy, intake));
    // Stop roller and partially stow the intake
    controller.triangle().onTrue(Commands.runOnce(intake::partialStow, intake));

    // Static 2-meter shot with no heading control
    staticShootCmd2m = new StaticShootCommand(shooter, hood, feeder, rollerFloor, intake, 2.0);
    controller.square().whileTrue(staticShootCmd2m);

    // Static 3.5-meter shot with no heading control
    staticShootCmd35m = new StaticShootCommand(shooter, hood, feeder, rollerFloor, intake, 3.5);
    controller.circle().whileTrue(staticShootCmd35m);

    // Eject game piece: reverses intake roller, feeder, and roller floor to clear jams
    controller
        .povDown()
        .whileTrue(
            Commands.run(
                () -> {
                  intake.eject();
                  feeder.runReverse();
                  rollerFloor.runReverse();
                },
                intake,
                feeder,
                rollerFloor))
        .onFalse(
            Commands.runOnce(
                () -> {
                  feeder.stop();
                  rollerFloor.stop();
                },
                feeder,
                rollerFloor));

    // // Manual start/stop for shooter and hood,
    // // based on dashboard submited values - for tunning
    // controller.povUp().onTrue(Commands.runOnce(shooter::runManualVelocity, shooter));
    // controller.povUp().onTrue(Commands.runOnce(hood::setManualAngle, hood));
    // controller.povDown().onTrue(Commands.runOnce(shooter::stop, shooter));
    // controller.povDown().onTrue(Commands.runOnce(() -> hood.setAngle(0.0), hood));

    // L1: aim at hub and shoot. Left joystick still controls XY movement.
    // We store the command so Vision can check if shooting is active.
    shootCommand =
        new ShootCommand(
            drive,
            shooter,
            hood,
            feeder,
            rollerFloor,
            intake,
            () -> -controller.getLeftY(),
            () -> -controller.getLeftX());
    controller.L1().whileTrue(shootCommand);

    // Reset gyro to 0 degrees when options button is pressed
    controller
        .options()
        .onTrue(
            Commands.runOnce(
                    () ->
                        drive.setPose(
                            new Pose2d(drive.getPose().getTranslation(), Rotation2d.kZero)),
                    drive)
                .ignoringDisable(true));
  }

  /** Returns camera transforms in left, right, back order to match the VisionIO constructor. */
  private static Transform3d[] cameraTransforms() {
    return new Transform3d[] {
      VisionConstants.ROBOT_TO_LIMELIGHT_LEFT,
      VisionConstants.ROBOT_TO_LIMELIGHT_RIGHT,
      VisionConstants.ROBOT_TO_LIMELIGHT_BACK
    };
  }

  /** Called every loop to update 3D component poses for AdvantageScope visualization. */
  public void updateVisualization() {
    // Log robot pose for the AdvantageScope field view
    Logger.recordOutput("RobotPose", drive.getPose());

    // Component 0: Intake pivot (0 rot = deployed down, 0.33 rot = stowed)
    double intakeAngleRad = -intake.getPivotPosition() * 2 * Math.PI;

    // Component 1: Hopper - follows the intake out on first deploy, then stays extended
    hopperExtendProgress =
        Math.max(
            hopperExtendProgress,
            1.0 - intake.getPivotPosition() / IntakeConstants.PIVOT_STOWED_ROTATIONS);
    double hopperOffsetX = Math.max(0.0, Math.min(0.29, hopperExtendProgress * 0.29));

    // Component 2: Hood (0 rot = stowed, 1.4 rot = 32 degrees physical angle)
    double hoodAngleRad = -hood.getPosition() * (32.0 / 1.4) * Math.PI / 180.0;

    Logger.recordOutput("ZeroedComponentPoses", ZEROED_COMPONENT_POSES);
    finalComponentPoses[0] =
        new Pose3d(0.281, 0.0, 0.195, new Rotation3d(0.0, intakeAngleRad, 0.0));
    finalComponentPoses[1] = new Pose3d(0.159 + hopperOffsetX, 0.0, 0.395, new Rotation3d());
    finalComponentPoses[2] = new Pose3d(-0.283, 0.0, 0.485, new Rotation3d(0.0, hoodAngleRad, 0.0));
    Logger.recordOutput("FinalComponentPoses", finalComponentPoses);
  }

  /** Called each simulation period to log physics state for AdvantageScope. */
  public void updateSimulation() {
    if (driveSimulation == null) return;
    Logger.recordOutput("MapleSimRobotPose", driveSimulation.getSimulatedDriveTrainPose());
    // Log fuel counts across the robot for debugging in sim
    Logger.recordOutput(
        "MapleSimFuelPositions", SimulatedArena.getInstance().getGamePiecesArrayByType("Fuel"));
    Logger.recordOutput(
        "Sim/ArenaFuelCount", SimulatedArena.getInstance().getGamePiecesArrayByType("Fuel").length);
    Logger.recordOutput("Sim/FuelInAir", SimulatedArena.getInstance().gamePieceLaunched().size());
    Logger.recordOutput("Sim/RobotFuelCount", intake.getGamePieceCount());
    Logger.recordOutput("Sim/IntakeBuffer", intake.getIntakeBufferCount());
  }

  /**
   * Called at the start of auto to tell vision the pose has already been set. This lets vision
   * start adding corrections right away instead of waiting.
   */
  public void notifyAutoStart() {
    vision.markSeeded();
  }

  /** Returns the autonomous command selected on the dashboard. */
  public Command getAutonomousCommand() {
    return autoChooser.get();
  }
}
