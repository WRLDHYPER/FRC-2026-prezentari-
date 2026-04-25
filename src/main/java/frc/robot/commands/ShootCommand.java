package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.constants.Constants;
import frc.robot.constants.ShootComConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.feeder.Feeder;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.rollerfloor.RollerFloor;
import frc.robot.subsystems.shooter.Shooter;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

/**
 * Aims the robot at the correct target (hub or pass zone) based on field position, interpolates
 * shooter velocity and hood angle from distance LUTs, then feeds fuel once the heading is locked
 * and the shooter is at speed. Gradually retracts the intake to push remaining fuel into the feeder
 * while shooting. On release, redeploys the intake and leaves the shooter idling at low voltage.
 */
public class ShootCommand extends Command {

  private enum TargetType {
    HUB,
    PASS_1,
    PASS_2
  }

  private static final double DEADBAND = 0.1;
  // Cached Rotation2d for π — avoids allocating a new object each execute() cycle.
  private static final Rotation2d ROT_PI = new Rotation2d(Math.PI);

  private final Drive drive;
  private final Shooter shooter;
  private final Hood hood;
  private final Feeder feeder;
  private final RollerFloor rollerFloor;
  private final Intake intake;
  private final DoubleSupplier xSupplier;
  private final DoubleSupplier ySupplier;
  // In auto mode, PathPlanner owns the drive subsystem; we read pose but don't require or command
  // it
  private final boolean autoMode;

  private final ProfiledPIDController headingController =
      new ProfiledPIDController(
          ShootComConstants.HEADING_KP,
          0.0,
          ShootComConstants.HEADING_KD,
          new TrapezoidProfile.Constraints(
              ShootComConstants.HEADING_MAX_VEL_RAD_PER_S,
              ShootComConstants.HEADING_MAX_ACCEL_RAD_PER_S2));

  private TargetType targetType = TargetType.HUB;
  // Current target heading — stored as field so isReadyToFire() can read it without recalculating
  private Rotation2d currentTargetHeading = Rotation2d.kZero;

  /**
   * Aims and shoots with no manual translation. Heading locks to target and robot holds position
   * while aiming.
   */
  public ShootCommand(
      Drive drive,
      Shooter shooter,
      Hood hood,
      Feeder feeder,
      RollerFloor rollerFloor,
      Intake intake) {
    this(drive, shooter, hood, feeder, rollerFloor, intake, () -> 0.0, () -> 0.0);
  }

  /**
   * Auto mode: reads pose from drive for targeting but does NOT require or command drive, allowing
   * PathPlanner to own the drive subsystem in a parallel composition.
   */
  public ShootCommand(
      Drive drive,
      Shooter shooter,
      Hood hood,
      Feeder feeder,
      RollerFloor rollerFloor,
      Intake intake,
      boolean autoMode) {
    this.drive = drive;
    this.shooter = shooter;
    this.hood = hood;
    this.feeder = feeder;
    this.rollerFloor = rollerFloor;
    this.intake = intake;
    this.xSupplier = () -> 0.0;
    this.ySupplier = () -> 0.0;
    this.autoMode = autoMode;
    headingController.enableContinuousInput(-Math.PI, Math.PI);
    // Drive intentionally excluded — PathPlanner owns it in auto
    addRequirements(shooter, hood, feeder, rollerFloor, intake);
  }

  /**
   * Aims and shoots while allowing XY joystick translation. Heading is locked to the target; feeder
   * and roller floor only run once heading and shooter speed are both ready.
   */
  public ShootCommand(
      Drive drive,
      Shooter shooter,
      Hood hood,
      Feeder feeder,
      RollerFloor rollerFloor,
      Intake intake,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier) {
    this.drive = drive;
    this.shooter = shooter;
    this.hood = hood;
    this.feeder = feeder;
    this.rollerFloor = rollerFloor;
    this.intake = intake;
    this.xSupplier = xSupplier;
    this.ySupplier = ySupplier;
    this.autoMode = false;
    headingController.enableContinuousInput(-Math.PI, Math.PI);
    addRequirements(drive, shooter, hood, feeder, rollerFloor, intake);
  }

  @Override
  public void initialize() {
    headingController.reset(drive.getRotation().getRadians());
    updateTargetType();
    // Pre-seed shooter/hood so they start spinning before the first execute tick
    applyShooterState();
  }

  @Override
  public void execute() {
    updateTargetType();

    Pose2d pose = drive.getPose();
    Translation2d target = getTarget();

    double dx = target.getX() - pose.getX();
    double dy = target.getY() - pose.getY();
    double distance = Math.hypot(dx, dy);

    currentTargetHeading = new Rotation2d(dx, dy).plus(ROT_PI);

    // Always spin up shooter and position hood
    shooter.runVelocity(ShootComConstants.SHOOT_VELOCITY_LUT.get(distance));
    hood.setAngle(ShootComConstants.HOOD_ANGLE_LUT.get(distance));

    // Only feed once heading is locked and shooter is at speed
    boolean ready = isReadyToFire();
    shooter.setSimFiringEnabled(ready);
    if (ready) {
      rollerFloor.runForward();
      feeder.runForward();
      // Slowly retract intake toward partial stow each cycle to push fuel toward the feeder
      // without jamming. slowPartialStow() is idempotent once the state is active.
      intake.slowPartialStow();
    }
    Logger.recordOutput("ShootCommand/TargetType", targetType.toString());
    Logger.recordOutput("ShootCommand/DistanceMeters", distance);
    Logger.recordOutput("ShootCommand/TargetHeadingDeg", currentTargetHeading.getDegrees());
    Logger.recordOutput("ShootCommand/ReadyToFire", ready);

    if (!autoMode) {
      double rawX = xSupplier.getAsDouble();
      double rawY = ySupplier.getAsDouble();

      boolean isFlipped =
          DriverStation.getAlliance().isPresent()
              && DriverStation.getAlliance().get() == Alliance.Red;

      double omega =
          headingController.calculate(
              drive.getRotation().getRadians(), currentTargetHeading.getRadians());

      if (Math.hypot(rawX, rawY) < DEADBAND) {
        drive.runVelocity(
            ChassisSpeeds.fromFieldRelativeSpeeds(
                new ChassisSpeeds(0, 0, omega),
                isFlipped ? drive.getRotation().plus(ROT_PI) : drive.getRotation()));
      } else {
        double linearMagnitude = MathUtil.applyDeadband(Math.hypot(rawX, rawY), DEADBAND);
        Rotation2d linearDirection = new Rotation2d(Math.atan2(rawY, rawX));
        linearMagnitude = linearMagnitude * linearMagnitude;

        Translation2d linearVelocity =
            new Pose2d(Translation2d.kZero, linearDirection)
                .transformBy(new Transform2d(linearMagnitude, 0.0, Rotation2d.kZero))
                .getTranslation();

        drive.runVelocity(
            ChassisSpeeds.fromFieldRelativeSpeeds(
                new ChassisSpeeds(
                    linearVelocity.getX() * drive.getMaxLinearSpeedMetersPerSec(),
                    linearVelocity.getY() * drive.getMaxLinearSpeedMetersPerSec(),
                    omega),
                isFlipped ? drive.getRotation().plus(ROT_PI) : drive.getRotation()));
      }
    }
  }

  @Override
  public void end(boolean interrupted) {
    // Disable sim firing before anything else so no stray shots fire during cleanup
    shooter.setSimFiringEnabled(false);
    // Leave the shooter spinning slowly so it spins up faster on the next shot
    shooter.runVolts(ShootComConstants.SHOOTER_IDLE_VOLTS);
    hood.retract();
    feeder.stop();
    rollerFloor.stop();
    if (!autoMode) {
      drive.stop();
    }
    // Redeploy the intake and resume intaking
    intake.deploy();
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  /**
   * True when both the heading error and shooter speed meet the readiness thresholds. Feeder and
   * roller floor are only activated in this state.
   */
  private boolean isReadyToFire() {
    double shooterError = Math.abs(shooter.getVelocity() - shooter.getVelocitySetpoint());
    boolean shooterOk = shooterError <= ShootComConstants.SHOOTER_READY_RPS_TOLERANCE;
    Logger.recordOutput("ShootCommand/ShooterErrorRPS", shooterError);
    if (autoMode) {
      // PathPlanner owns heading in auto — only gate on shooter speed
      return shooterOk;
    }
    double headingError =
        Math.abs(
            MathUtil.angleModulus(
                drive.getRotation().getRadians() - currentTargetHeading.getRadians()));
    boolean headingOk = headingError < ShootComConstants.HEADING_TOLERANCE_RADIANS;
    Logger.recordOutput("ShootCommand/HeadingErrorRad", headingError);
    return headingOk && shooterOk;
  }

  private void updateTargetType() {
    Pose2d pose = drive.getPose();
    if (isInShootZone(pose)) {
      targetType = TargetType.HUB;
    } else if (pose.getY() < ShootComConstants.PASS_ZONE_Y_THRESHOLD) {
      targetType = TargetType.PASS_1;
    } else {
      targetType = TargetType.PASS_2;
    }
  }

  /** Seed shooter velocity and hood angle from LUT at the current distance. */
  private void applyShooterState() {
    double distance = drive.getPose().getTranslation().getDistance(getTarget());
    shooter.runVelocity(ShootComConstants.SHOOT_VELOCITY_LUT.get(distance));
    hood.setAngle(ShootComConstants.HOOD_ANGLE_LUT.get(distance));
  }

  private Translation2d getTarget() {
    return switch (targetType) {
      case HUB -> flipIfRed(ShootComConstants.HUB_BLUE);
      case PASS_1 -> flipIfRed(ShootComConstants.PASS_ZONE_1_BLUE);
      case PASS_2 -> flipIfRed(ShootComConstants.PASS_ZONE_2_BLUE);
    };
  }

  /**
   * Returns true if the robot pose is inside the shoot zone. Zone is defined blue-side; X bound is
   * mirrored for Red alliance.
   */
  private boolean isInShootZone(Pose2d pose) {
    double x = pose.getX();
    double y = pose.getY();
    boolean isRed =
        DriverStation.getAlliance().isPresent()
            && DriverStation.getAlliance().get() == Alliance.Red;

    double xMax =
        isRed
            ? Constants.FIELD_LENGTH_METERS - ShootComConstants.SHOOT_ZONE_X_MAX
            : ShootComConstants.SHOOT_ZONE_X_MAX;

    boolean xInZone = isRed ? x >= xMax : x <= xMax;
    boolean yInZone =
        y >= ShootComConstants.SHOOT_ZONE_Y_MIN && y <= ShootComConstants.SHOOT_ZONE_Y_MAX;
    return xInZone && yInZone;
  }

  /** Flips a blue-side target translation to red-side when on Red alliance. */
  private Translation2d flipIfRed(Translation2d blueTarget) {
    boolean isRed =
        DriverStation.getAlliance().isPresent()
            && DriverStation.getAlliance().get() == Alliance.Red;
    return isRed
        ? new Translation2d(Constants.FIELD_LENGTH_METERS - blueTarget.getX(), blueTarget.getY())
        : blueTarget;
  }
}
