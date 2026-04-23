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
  /** Seconds between volleys. */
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
  /** Minimum and maximum fuel pieces fired per volley (inclusive). */
  private static final int VOLLEY_MIN = 2;

  private static final int VOLLEY_MAX = 4;
  /**
   * Maximum fuel pieces on the field at once. Matches the arena's initial spawn count so the field
   * never grows beyond its starting state. Hub scoring removes pieces, making room for new shots.
   */
  private static final int MAX_FIELD_FUEL_CAP = 192;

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

    // Attempt to score only when explicitly enabled (robot aimed + feeder running), shooter
    // spinning, cooldown elapsed, and robot has fuel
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

  private void launchVolley(double shooterRPS, int count) {
    // If the field is already saturated with fuel, skip adding more projectiles to the physics
    // world to prevent simulation slowdown
    int currentFieldFuel = SimulatedArena.getInstance().getGamePiecesArrayByType("Fuel").length;
    if (currentFieldFuel > MAX_FIELD_FUEL_CAP) return;

    Pose2d robotPose = robotPoseSupplier.get();
    // Shooter faces back: robot heading + 180°
    Rotation2d shooterFacing = robotPose.getRotation().plus(Rotation2d.fromDegrees(180));
    double speed = Math.max(shooterRPS * 2.0 * Math.PI * DRUM_RADIUS_METERS, MIN_LAUNCH_SPEED_MPS);

    // Compute required pitch angle to reach the hub opening using the low-arc (shallow) root.
    // The low arc (~14–45°) is physically achievable by the hood (0–32° range) and avoids the
    // near-90° high-arc root which causes trajectory instability in simulation.
    double horizDist = Math.hypot(robotPose.getX() - HUB_X, robotPose.getY() - HUB_Y);
    double deltaH = HUB_Z - LAUNCH_HEIGHT_METERS;
    double pitchDeg = Math.toDegrees(computeLowArcAngle(speed, horizDist, deltaH));
    Logger.recordOutput("ShooterSim/LaunchAngleDeg", pitchDeg);
    Logger.recordOutput("ShooterSim/LaunchSpeedMPS", speed);

    for (int i = 0; i < count; i++) {
      Translation2d shooterOffsetRobotFrame =
          new Translation2d(SHOOTER_OFFSET_X, SHOOTER_Y_OFFSETS[i]);
      final int idx = i;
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
