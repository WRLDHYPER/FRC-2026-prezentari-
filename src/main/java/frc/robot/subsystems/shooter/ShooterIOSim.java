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

/** Physics sim implementation of Shooter IO. Models all four motors on a single drum shaft. */
public class ShooterIOSim implements ShooterIO {
  private static final double MOI_KG_M2 = 0.003; // flywheel drum moment of inertia
  /** 4-inch drum radius (0.0508 m) used to convert RPS → exit speed. */
  private static final double DRUM_RADIUS_METERS = 0.0508;
  /** Minimum exit speed in m/s to register a scoring attempt. */
  private static final double MIN_LAUNCH_SPEED_MPS = 3.0;
  /** Minimum shooter speed (RPS) before the shooter is considered active. */
  private static final double MIN_SHOOTER_RPS = 5.0;
  /** Seconds between shots. One piece fired per shot, matching real single-drum behavior. */
  private static final double SHOT_COOLDOWN_SECONDS = 0.15;
  /** Shooter exit height above ground (m). */
  private static final double LAUNCH_HEIGHT_METERS = 0.52;
  /** Hub opening position on the field (field-frame, metres). */
  private static final double HUB_X = 4.5974;

  private static final double HUB_Y = 4.0345;
  /** Hub opening height above the floor (m) — ball must arrive at or below this. */
  private static final double HUB_Z = 1.85;
  /** Standard gravity (m/s²). */
  private static final double GRAVITY = 9.81;
  /**
   * Fallback pitch used when the physics solver has no real solution. 45° maximises range at any
   * given speed, giving the best chance of reaching the hub when the shooter is still spinning up.
   */
  private static final double FALLBACK_PITCH_DEGREES = 45.0;
  /**
   * Shooter offset from robot center along robot-X (positive = back, due to shooterFacing flip).
   */
  private static final double SHOOTER_OFFSET_X = 0.2;
  /** Y offsets (in robot frame) for the 4 exit points across the 0.61 m shooter width. */
  private static final double[] SHOOTER_Y_OFFSETS = {-0.23, -0.077, 0.077, 0.23};
  /** Minimum pieces fired per volley (inclusive). */
  private static final int VOLLEY_MIN = 1;
  /** Maximum pieces fired per volley — matches the 4 physical exit points on the drum. */
  private static final int VOLLEY_MAX = 4;

  // kV for 4x Kraken X60 FOC (the motor model used by this sim): 12 V / 97 RPS free speed
  private static final double SIM_KV_VOLTS_PER_RPS = 12.0 / 97.0;
  // Proportional gain for the sim velocity controller (sim-only, not related to hardware PID)
  private static final double SIM_KP_VOLTS_PER_RPS = 0.5;

  // All four Kraken X60 motors combined on one shaft, 1:1 gear ratio
  private final DCMotorSim sim;
  private double appliedVolts = 0.0;
  private double velocitySetpointRPS = 0.0;
  private boolean closedLoopActive = false;

  private final Supplier<Pose2d> robotPoseSupplier;
  private final IntSupplier fuelCount;
  private final IntUnaryOperator consumeFuel;
  private double shotCooldownTimer = SHOT_COOLDOWN_SECONDS; // start ready
  // Firing is only allowed when ShootCommand explicitly enables it (robot aimed + shooter at speed)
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

    // Debug logging: fuel accounting across the robot boundary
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
   * Launches {@code count} fuel pieces as {@link RebuiltFuelOnFly} projectiles aimed at the hub.
   *
   * <p>Conservation note: {@link org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltHub}
   * automatically ejects one piece back to the field via {@code addPieceWithVariance} whenever a
   * piece scores. Pieces that miss the hub land and become static field pieces via {@code
   * enableBecomesGamePieceOnFieldAfterTouchGround}. No additional respawn logic is needed here —
   * adding any would duplicate fuel in the simulation.
   */
  private void launchVolley(double shooterRPS, int count) {
    Pose2d robotPose = robotPoseSupplier.get();
    // Shooter faces back: robot heading + 180°
    Rotation2d shooterFacing = robotPose.getRotation().plus(Rotation2d.fromDegrees(180));
    double speed = Math.max(shooterRPS * 2.0 * Math.PI * DRUM_RADIUS_METERS, MIN_LAUNCH_SPEED_MPS);
    double deltaH = HUB_Z - LAUNCH_HEIGHT_METERS;

    // Direction perpendicular to shooter facing (for Y-offset lateral spread in world frame)
    double perpAngle = shooterFacing.getRadians() + Math.PI / 2.0;

    for (int i = 0; i < count; i++) {
      double yOffset = SHOOTER_Y_OFFSETS[i];
      Translation2d shooterOffsetRobotFrame = new Translation2d(SHOOTER_OFFSET_X, yOffset);

      // Compute actual barrel world position to get accurate distance to hub.
      // SHOOTER_OFFSET_X is along shooterFacing; yOffset is perpendicular to it.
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
   * Returns the low-arc launch angle (radians) to travel {@code horizDist} m horizontally and rise
   * {@code deltaH} m vertically at the given exit {@code speed}.
   *
   * <p>Derived from the projectile identity:
   *
   * <pre>deltaH = d·tan θ − g·d²·(1 + tan²θ) / (2·v²)</pre>
   *
   * which is quadratic in {@code tan θ}. We pick the low-arc (shallower) root, which produces
   * angles in the 14–45° range that match the hood's physical limits (0–32°) and are numerically
   * stable in simulation. The high-arc root yields ~88° at typical distances, causing instability.
   *
   * <p>Callers must ensure {@code discriminant ≥ 0} before calling (i.e. speed is sufficient).
   */
  private static double computeLowArcAngle(double speed, double horizDist, double deltaH) {
    // A·tan²θ − d·tan θ + (deltaH + A) = 0,  where A = g·d²/(2·v²)
    double A = GRAVITY * horizDist * horizDist / (2.0 * speed * speed);
    double discriminant = horizDist * horizDist - 4.0 * A * (deltaH + A);
    if (discriminant < 0.0) {
      return Math.toRadians(FALLBACK_PITCH_DEGREES);
    }
    double sqrtDisc = Math.sqrt(discriminant);
    // Low-arc root (−): shallower angle, fast flat-ish trajectory toward the hub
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
