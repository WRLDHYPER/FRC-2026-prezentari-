package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.ShootCommand;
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
import frc.robot.util.HubShiftUtil;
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

  // Hopper deploy progress: 0.0 = fully retracted, 1.0 = fully extended. Latches at its maximum
  // so the hopper smoothly follows the intake during first deployment, then stays extended.
  private double hopperExtendProgress = 0.0;

  // Pre-allocated visualization arrays — avoids allocating new Pose3d[] every 20 ms.
  private static final Pose3d[] ZEROED_COMPONENT_POSES = {new Pose3d(), new Pose3d(), new Pose3d()};
  private final Pose3d[] finalComponentPoses = new Pose3d[3];

  // Stored so Vision can poll isScheduled() for its shoot-reseed logic.
  private ShootCommand shootCommand = null;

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
                () -> shootCommand != null && shootCommand.isScheduled(),
                cameraTransforms(),
                new VisionIOLimelight("limelight-left"),
                new VisionIOLimelight("limelight-right"),
                new VisionIOLimelight("limelight-front"),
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
        // Sync odometry to the simulation's spawn pose (odometry defaults to (0,0,0°))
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
                () -> shootCommand != null && shootCommand.isScheduled(),
                cameraTransforms(),
                new VisionIOSim(
                    driveSimulation::getSimulatedDriveTrainPose,
                    VisionConstants.ROBOT_TO_LIMELIGHT_LEFT),
                new VisionIOSim(
                    driveSimulation::getSimulatedDriveTrainPose,
                    VisionConstants.ROBOT_TO_LIMELIGHT_RIGHT),
                new VisionIOSim(
                    driveSimulation::getSimulatedDriveTrainPose,
                    VisionConstants.ROBOT_TO_LIMELIGHT_FRONT),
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
        vision =
            new Vision(
                drive, new VisionIO() {}, new VisionIO() {}, new VisionIO() {}, new VisionIO() {});
        break;
    }

    // Set up auto routines
    autoChooser =
        new LoggedDashboardChooser<>("Auto Choices", AutoBuilder.buildAutoChooser("None"));

    // Set up SysId routines
    autoChooser.addOption(
        "Drive Wheel Radius Characterization", DriveCommands.wheelRadiusCharacterization(drive));
    autoChooser.addOption(
        "Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Forward)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Reverse)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    autoChooser.addOption(
        "Drive SysId (Dynamic Forward)", drive.sysIdDynamic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Dynamic Reverse)", drive.sysIdDynamic(SysIdRoutine.Direction.kReverse));

    configureButtonBindings();
  }

  private void configureButtonBindings() {
    // Default command, normal field-relative drive (rotation capped at 70%)
    drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            drive,
            () -> -controller.getLeftY(),
            () -> -controller.getLeftX(),
            () -> -controller.getRightX() * 0.8));

    // R1: heading lock to nearest cardinal parallel to field walls (0° or 180°), XY still active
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
    // Stop roller and retract intake to stowed
    controller.triangle().onTrue(Commands.runOnce(intake::partialStow, intake));

    controller.circle().onTrue(Commands.runOnce(feeder::runForward, feeder));
    controller.circle().onTrue(Commands.runOnce(rollerFloor::runForward, rollerFloor));
    controller.square().onTrue(Commands.runOnce(feeder::stop, feeder));
    controller.square().onTrue(Commands.runOnce(rollerFloor::stop, rollerFloor));
    // D-pad up: apply manual RPS + hood angle from dashboard ("/Shooter/Tuning/ManualRPS",
    // "/Hood/Tuning/ManualAngle")
    controller.povUp().onTrue(Commands.runOnce(shooter::runManualVelocity, shooter));
    controller.povUp().onTrue(Commands.runOnce(hood::setManualAngle, hood));
    controller.povDown().onTrue(Commands.runOnce(shooter::stop, shooter));
    controller.povDown().onTrue(Commands.runOnce(() -> hood.setAngle(0.0), hood));

    // Shoot: autoaim to hub, velocity-controlled shooter, run feeder while L1 is held
    // XY translation remains active via left joystick; heading locks to hub.
    // shootCommand is stored so Vision can poll isScheduled() for its shoot-reseed path.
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

    // Rumble controller for 0.3s when a shift is about to end (≤5s remaining in current shift)
    new Trigger(
            () ->
                DriverStation.isTeleopEnabled()
                    && HubShiftUtil.getInstance().getShiftTimeRemaining()
                        <= HubShiftUtil.RUMBLE_WARNING_SECS
                    && HubShiftUtil.getInstance().getShiftTimeRemaining() >= 0)
        .onTrue(
            Commands.runOnce(() -> controller.setRumble(RumbleType.kBothRumble, 1.0))
                .andThen(Commands.waitSeconds(0.3))
                .andThen(
                    Commands.runOnce(() -> controller.setRumble(RumbleType.kBothRumble, 0.0))));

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

  /**
   * Camera transforms in left, right, front, back order — matches the VisionIO constructor order.
   */
  private static Transform3d[] cameraTransforms() {
    return new Transform3d[] {
      VisionConstants.ROBOT_TO_LIMELIGHT_LEFT,
      VisionConstants.ROBOT_TO_LIMELIGHT_RIGHT,
      VisionConstants.ROBOT_TO_LIMELIGHT_FRONT,
      VisionConstants.ROBOT_TO_LIMELIGHT_BACK
    };
  }

  /** Called every robot period to log 3D component poses for AdvantageScope visualization. */
  public void updateVisualization() {
    // Robot pose for AdvantageScope field/3D views
    Logger.recordOutput("RobotPose", drive.getPose());

    // Component 0: Intake pivot — 0 rot = deployed (down), ~0.33 rot = stowed (~120°)
    double intakeAngleRad = -intake.getPivotPosition() * 2 * Math.PI;

    // Component 1: Hopper — tracks the pivot during first deployment, then permanently latches
    // at its furthest-extended position. Retracting the arm later does not pull the hopper back.
    hopperExtendProgress =
        Math.max(
            hopperExtendProgress,
            1.0 - intake.getPivotPosition() / IntakeConstants.PIVOT_STOWED_ROTATIONS);
    double hopperOffsetX = Math.max(0.0, Math.min(0.29, hopperExtendProgress * 0.29));

    // Component 2: Hood — 0 rot = 0°, 1.4 rot = 32° physical angle
    double hoodAngleRad = -hood.getPosition() * (32.0 / 1.4) * Math.PI / 180.0;

    Logger.recordOutput("ZeroedComponentPoses", ZEROED_COMPONENT_POSES);
    finalComponentPoses[0] =
        new Pose3d(0.281, 0.0, 0.195, new Rotation3d(0.0, intakeAngleRad, 0.0));
    finalComponentPoses[1] = new Pose3d(0.159 + hopperOffsetX, 0.0, 0.395, new Rotation3d());
    finalComponentPoses[2] = new Pose3d(-0.283, 0.0, 0.485, new Rotation3d(0.0, hoodAngleRad, 0.0));
    Logger.recordOutput("FinalComponentPoses", finalComponentPoses);
  }

  /** Called each simulation period to log physics ground truth for AdvantageScope. */
  public void updateSimulation() {
    if (driveSimulation == null) return;
    Logger.recordOutput("MapleSimRobotPose", driveSimulation.getSimulatedDriveTrainPose());
    // Fuel accounting logs for debugging conservation.
    // ArenaFuelCount = real static field pieces + in-flight projectiles + ~48 outpost virtual.
    // FuelInAir = in-flight projectiles only (subset of ArenaFuelCount).
    // IntakeBuffer = pieces contacted by intake but not yet transferred to robot hopper.
    // Conservation: (ArenaFuelCount - FuelInAir) + RobotFuelCount + IntakeBuffer ≈ 192 (constant).
    Logger.recordOutput(
        "MapleSimFuelPositions", SimulatedArena.getInstance().getGamePiecesArrayByType("Fuel"));
    Logger.recordOutput(
        "Sim/ArenaFuelCount", SimulatedArena.getInstance().getGamePiecesArrayByType("Fuel").length);
    Logger.recordOutput("Sim/FuelInAir", SimulatedArena.getInstance().gamePieceLaunched().size());
    Logger.recordOutput("Sim/RobotFuelCount", intake.getGamePieceCount());
    Logger.recordOutput("Sim/IntakeBuffer", intake.getIntakeBufferCount());
  }

  /**
   * Resets all sim-side fuel state after a field reset. Clears the intake simulation's ghost-piece
   * buffer so stale pieces from the previous run don't inflate conservation counts.
   */
  public void resetSimState() {
    intake.resetFuelState();
  }

  /** Returns the autonomous command selected on the dashboard. */
  public Command getAutonomousCommand() {
    return autoChooser.get();
  }
}
