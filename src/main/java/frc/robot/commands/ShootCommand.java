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
import frc.robot.Constants;
import frc.robot.Constants.ShootConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.shooter.Shooter;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

/**
 * Aims the robot at the correct target (hub or pass zone) based on field position, interpolates
 * shooter voltage and hood angle from distance LUTs, and drives field-relative while locking
 * heading. X-locks the drivetrain when no joystick input is present.
 */
public class ShootCommand extends Command {

  private enum TargetType {
    HUB,
    PASS_1,
    PASS_2
  }

  private static final double DEADBAND = 0.1;

  private final Drive drive;
  private final Shooter shooter;
  private final Hood hood;
  private final DoubleSupplier xSupplier;
  private final DoubleSupplier ySupplier;

  private final ProfiledPIDController headingController =
      new ProfiledPIDController(
          ShootConstants.HEADING_KP,
          0.0,
          ShootConstants.HEADING_KD,
          new TrapezoidProfile.Constraints(
              ShootConstants.HEADING_MAX_VEL_RAD_PER_S,
              ShootConstants.HEADING_MAX_ACCEL_RAD_PER_S2));

  private TargetType targetType = TargetType.HUB;

  /**
   * Aims and shoots with no manual translation. Heading locks to target, drivetrain X-locks when
   * aligned.
   */
  public ShootCommand(Drive drive, Shooter shooter, Hood hood) {
    this(drive, shooter, hood, () -> 0.0, () -> 0.0);
  }

  /**
   * Aims and shoots while allowing XY joystick translation. Heading is locked to the target;
   * drivetrain X-locks only when joystick input is below the deadband.
   */
  public ShootCommand(
      Drive drive, Shooter shooter, Hood hood, DoubleSupplier xSupplier, DoubleSupplier ySupplier) {
    this.drive = drive;
    this.shooter = shooter;
    this.hood = hood;
    this.xSupplier = xSupplier;
    this.ySupplier = ySupplier;
    headingController.enableContinuousInput(-Math.PI, Math.PI);
    addRequirements(drive, shooter, hood);
  }

  @Override
  public void initialize() {
    headingController.reset(drive.getRotation().getRadians());
    updateTargetType();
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

    Rotation2d targetHeading =
        new Rotation2d(dx, dy)
            .plus(Rotation2d.fromRadians(ShootConstants.SHOOTER_HEADING_OFFSET_RADIANS));

    // Set shooter and hood from LUT based on current distance
    shooter.runVolts(ShootConstants.SHOOT_VOLTAGE_LUT.get(distance));
    hood.setAngle(ShootConstants.HOOD_ANGLE_LUT.get(distance));

    Logger.recordOutput("ShootCommand/TargetType", targetType.toString());
    Logger.recordOutput("ShootCommand/DistanceMeters", distance);
    Logger.recordOutput("ShootCommand/TargetHeadingDeg", targetHeading.getDegrees());

    double rawX = xSupplier.getAsDouble();
    double rawY = ySupplier.getAsDouble();

    if (Math.hypot(rawX, rawY) < DEADBAND) {
      // No input, hold position with X-lock
      drive.stopWithX();
    } else {
      // XY translation with heading locked to target
      double linearMagnitude = MathUtil.applyDeadband(Math.hypot(rawX, rawY), DEADBAND);
      Rotation2d linearDirection = new Rotation2d(Math.atan2(rawY, rawX));
      linearMagnitude = linearMagnitude * linearMagnitude; // square for precision

      Translation2d linearVelocity =
          new Pose2d(Translation2d.kZero, linearDirection)
              .transformBy(new Transform2d(linearMagnitude, 0.0, Rotation2d.kZero))
              .getTranslation();

      double omega =
          headingController.calculate(drive.getRotation().getRadians(), targetHeading.getRadians());

      boolean isFlipped =
          DriverStation.getAlliance().isPresent()
              && DriverStation.getAlliance().get() == Alliance.Red;

      drive.runVelocity(
          ChassisSpeeds.fromFieldRelativeSpeeds(
              new ChassisSpeeds(
                  linearVelocity.getX() * drive.getMaxLinearSpeedMetersPerSec(),
                  linearVelocity.getY() * drive.getMaxLinearSpeedMetersPerSec(),
                  omega),
              isFlipped ? drive.getRotation().plus(new Rotation2d(Math.PI)) : drive.getRotation()));
    }
  }

  @Override
  public void end(boolean interrupted) {
    shooter.stop();
    hood.stop();
    drive.stop();
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  private void updateTargetType() {
    Pose2d pose = drive.getPose();
    if (isInShootZone(pose)) {
      targetType = TargetType.HUB;
    } else if (pose.getY() < ShootConstants.PASS_ZONE_Y_THRESHOLD) {
      targetType = TargetType.PASS_1;
    } else {
      targetType = TargetType.PASS_2;
    }
  }

  /** Seed shooter voltage and hood angle from LUT at the current distance. */
  private void applyShooterState() {
    double distance = drive.getPose().getTranslation().getDistance(getTarget());
    shooter.runVolts(ShootConstants.SHOOT_VOLTAGE_LUT.get(distance));
    hood.setAngle(ShootConstants.HOOD_ANGLE_LUT.get(distance));
  }

  private Translation2d getTarget() {
    return switch (targetType) {
      case HUB -> flipIfRed(ShootConstants.HUB_BLUE);
      case PASS_1 -> flipIfRed(ShootConstants.PASS_ZONE_1_BLUE);
      case PASS_2 -> flipIfRed(ShootConstants.PASS_ZONE_2_BLUE);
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
            ? Constants.FIELD_LENGTH_METERS - ShootConstants.SHOOT_ZONE_X_MAX
            : ShootConstants.SHOOT_ZONE_X_MAX;

    boolean xInZone = isRed ? x >= xMax : x <= xMax;
    boolean yInZone = y >= ShootConstants.SHOOT_ZONE_Y_MIN && y <= ShootConstants.SHOOT_ZONE_Y_MAX;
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
