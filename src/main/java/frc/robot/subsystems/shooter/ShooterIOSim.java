package frc.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import java.util.Arrays;
import java.util.concurrent.ThreadLocalRandom;
import java.util.function.IntSupplier;
import java.util.function.IntUnaryOperator;
import java.util.function.Supplier;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnFly;
import org.littletonrobotics.junction.Logger;

/** Physics sim for the shooter. Models all four motors on one shared drum shaft. */
public class ShooterIOSim implements ShooterIO {
  private static final double MOI_KG_M2 = 0.003; // drum moment of inertia
  /** 4-inch drum radius in meters, used to convert RPS to exit speed. */
  private static final double DRUM_RADIUS_METERS = 0.0508;
  /** Minimum launch speed in m/s to count as a scoring attempt. */
  private static final double MIN_LAUNCH_SPEED_MPS = 3.0;
  /** Minimum shooter speed in RPS before the shooter is considered active. */
  private static final double MIN_SHOOTER_RPS = 5.0;
  /** Time between shots in seconds. */
  private static final double SHOT_COOLDOWN_SECONDS = 0.15;
  /** Height of the shooter exit above the floor in meters. */
  private static final double LAUNCH_HEIGHT_METERS = 0.52;
  /** Hub position on the field in meters. */
  private static final double HUB_X = 4.5974;

  private static final double HUB_Y = 4.0345;
  /** Hub opening height above the floor in meters. */
  private static final double HUB_Z = 1.85;
  /** Gravity in m/s^2. */
  private static final double GRAVITY = 9.81;
  /**
   * Fallback launch angle when no valid solution exists. 45 degrees gives the best range
   * and is used when the shooter is still spinning up.
   */
  private static final double FALLBACK_PITCH_DEGREES = 45.0;
  /** How far the shooter is from the robot center along the robot X axis in meters. */
  private static final double SHOOTER_OFFSET_X = 0.2;
  /** Y offsets for the 4 barrel positions across the shooter width. */
  private static final double[] SHOOTER_Y_OFFSETS = {-0.23, -0.077, 0.077, 0.23};
  /** Min pieces fired per volley. */
  private static final int VOLLEY_MIN = 1;
  /** Max pieces fired per volley, one per barrel. */
  private static final int VOLLEY_MAX = 4;

  // kV for 4x Kraken X60 FOC: 12 V divided by free speed in RPS
  private static final double SIM_KV_VOLTS_PER_RPS = 12.0 / 97.0;
  // Proportional gain for the sim velocity controller (not related to hardware PID)
  private static final double SIM_KP_VOLTS_PER_RPS = 0.5;

  // Four Kraken X60 motors combined on one shaft at 1:1
  private final DCMotorSim sim;
  private double appliedVolts = 0.0;
  private double velocitySetpointRPS = 0.0;
  private boolean closedLoopActive = false;

  private final Supplier<Pose2d> robotPoseSupplier;
  private final IntSupplier fuelCount;
  private final IntUnaryOperator consumeFuel;
  private double shotCooldownTimer = SHOT_COOLDOWN_SECONDS; // start ready
  // Only fire when ShootCommand says we are aimed and at speed
  private boolean firingEnabled = false;

  public ShooterIOSim() {
    this(null, () -> 0, n -> 0);
  }

  /**
   * @param robotPoseSupplier supplies the current simulated robot pose (field frame)
   * @param fuelCount supplies how many fuel pieces are in the robot hopper
   * @param consumeFuel consumes up to N fuel pieces; returns how many were consumed
   */
  public ShooterIOSim(
      Supplier<Pose2d> robotPoseSupplier, IntSupplier fuelCount, IntUnaryOperator consumeFuel) {
    DCMotor gearbox = DCMotor.getKrakenX60Foc(4);
    sim = new DCMotorSim(LinearSystemId.createDCMotorSystem(gearbox, MOI_KG_M2, 1.0), gearbox);
    this.robotPoseSupplier = robotPoseSupplier;
    this.fuelCount = fuelCount;
    this.consumeFuel = consumeFuel;
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    if (closedLoopActive) {
      double currentRPS = sim.getAngularVelocityRPM() / 60.0;
      appliedVolts =
          SIM_KV_VOLTS_PER_RPS * velocitySetpointRPS
              + SIM_KP_VOLTS_PER_RPS * (velocitySetpointRPS - currentRPS);
    }
    sim.setInputVoltage(MathUtil.clamp(appliedVolts, -12.0, 12.0));
    sim.update(0.02);

    Arrays.fill(inputs.connected, true);
    inputs.velocityRotPerSec = sim.getAngularVelocityRPM() / 60.0;
    inputs.appliedVolts = appliedVolts;
    Arrays.fill(inputs.currentAmps, Math.abs(sim.getCurrentDrawAmps()) / 4.0);

    shotCooldownTimer += 0.02;

    // Log fuel counts for debugging
    int fuelInAir = SimulatedArena.getInstance().gamePieceLaunched().size();
    Logger.recordOutput("ShooterSim/FuelInAir", fuelInAir);
    Logger.recordOutput("ShooterSim/FuelOnRobot", fuelCount.getAsInt());
    Logger.recordOutput("ShooterSim/FiringEnabled", firingEnabled);
    Logger.recordOutput(
        "ShooterSim/CooldownRemainingSec",
        Math.max(0.0, SHOT_COOLDOWN_SECONDS - shotCooldownTimer));

    if (firingEnabled
        && robotPoseSupplier != null
        && inputs.velocityRotPerSec >= MIN_SHOOTER_RPS
        && shotCooldownTimer >= SHOT_COOLDOWN_SECONDS
        && fuelCount.getAsInt() > 0) {

      int volley = ThreadLocalRandom.current().nextInt(VOLLEY_MIN, VOLLEY_MAX + 1);
      int toFire = Math.min(volley, fuelCount.getAsInt());
      int fired = consumeFuel.applyAsInt(toFire);
      if (fired > 0) {
        launchVolley(inputs.velocityRotPerSec, fired);
        shotCooldownTimer = 0.0;
      }
    }
  }

  /**
   * Launches the given number of fuel pieces toward the hub.
   * The hub automatically ejects pieces back to the field when scored, so no extra
   * respawn logic is needed here.
   */
  private void launchVolley(double shooterRPS, int count) {
    Pose2d robotPose = robotPoseSupplier.get();
    // Shooter faces back, so add 180 degrees to get the shooting direction
    Rotation2d shooterFacing = robotPose.getRotation().plus(Rotation2d.fromDegrees(180));
    double speed = Math.max(shooterRPS * 2.0 * Math.PI * DRUM_RADIUS_METERS, MIN_LAUNCH_SPEED_MPS);
    double deltaH = HUB_Z - LAUNCH_HEIGHT_METERS;

    // Perpendicular direction for spreading barrel positions in the world frame
    double perpAngle = shooterFacing.getRadians() + Math.PI / 2.0;

    for (int i = 0; i < count; i++) {
      double yOffset = SHOOTER_Y_OFFSETS[i];
      Translation2d shooterOffsetRobotFrame = new Translation2d(SHOOTER_OFFSET_X, yOffset);

      // Find the actual barrel position in the world to get an accurate distance to the hub.
      double barrelX =
          robotPose.getX()
              + SHOOTER_OFFSET_X * shooterFacing.getCos()
              + yOffset * Math.cos(perpAngle);
      double barrelY =
          robotPose.getY()
              + SHOOTER_OFFSET_X * shooterFacing.getSin()
              + yOffset * Math.sin(perpAngle);
      double horizDist = Math.hypot(barrelX - HUB_X, barrelY - HUB_Y);

      double pitchDeg = Math.toDegrees(computeLowArcAngle(speed, horizDist, deltaH));
      final int idx = i;
      Logger.recordOutput("ShooterSim/Barrel" + idx + "/HorizDistM", horizDist);
      Logger.recordOutput("ShooterSim/Barrel" + idx + "/LaunchAngleDeg", pitchDeg);

      SimulatedArena.getInstance()
          .addGamePieceProjectile(
              new RebuiltFuelOnFly(
                      robotPose.getTranslation(),
                      shooterOffsetRobotFrame,
                      new ChassisSpeeds(),
                      shooterFacing,
                      Meters.of(LAUNCH_HEIGHT_METERS),
                      MetersPerSecond.of(speed),
                      Degrees.of(pitchDeg))
                  .withProjectileTrajectoryDisplayCallBack(
                      trajectory ->
                          Logger.recordOutput(
                              "ShooterSim/Trajectory/" + idx, trajectory.toArray(new Pose3d[0]))));
    }
    Logger.recordOutput("ShooterSim/LaunchSpeedMPS", speed);
  }

  /**
   * Calculates the shallow launch angle in radians needed to reach the target.
   * Uses projectile physics to solve for the angle. Falls back to 45 degrees if
   * no valid solution exists (speed too low to reach the target).
   */
  private static double computeLowArcAngle(double speed, double horizDist, double deltaH) {
    double A = GRAVITY * horizDist * horizDist / (2.0 * speed * speed);
    double discriminant = horizDist * horizDist - 4.0 * A * (deltaH + A);
    if (discriminant < 0.0) {
      return Math.toRadians(FALLBACK_PITCH_DEGREES);
    }
    double sqrtDisc = Math.sqrt(discriminant);
    // Use the shallower root for a flatter, faster trajectory
    double tanLow = (horizDist - sqrtDisc) / (2.0 * A);
    double angleLow = Math.atan(tanLow);
    if (angleLow > 0.0) return angleLow;
    return Math.toRadians(FALLBACK_PITCH_DEGREES);
  }

  @Override
  public void setVoltage(double volts) {
    closedLoopActive = false;
    appliedVolts = volts;
  }

  @Override
  public void setVelocity(double rotationsPerSecond) {
    closedLoopActive = true;
    velocitySetpointRPS = rotationsPerSecond;
  }

  @Override
  public void setFiringEnabled(boolean enabled) {
    firingEnabled = enabled;
  }
}
