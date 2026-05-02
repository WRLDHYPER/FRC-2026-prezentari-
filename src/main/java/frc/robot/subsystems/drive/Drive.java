package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.*;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.pathfinding.Pathfinding;
import com.pathplanner.lib.util.PathPlannerLogging;
import edu.wpi.first.hal.FRCNetComm.tInstances;
import edu.wpi.first.hal.FRCNetComm.tResourceType;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.constants.Constants;
import frc.robot.constants.Constants.Mode;
import frc.robot.generated.TunerConstants;
import frc.robot.util.LocalADStarAK;
import java.util.Optional;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import java.util.function.Consumer;
import org.ironmaple.simulation.drivesims.COTS;
import org.ironmaple.simulation.drivesims.configs.DriveTrainSimulationConfig;
import org.ironmaple.simulation.drivesims.configs.SwerveModuleSimulationConfig;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Drive extends SubsystemBase {
  static final double ODOMETRY_FREQUENCY = 250.0;
  // Max plausible wheel travel per 250 Hz odometry sample (4 ms). Robot top speed ~5 m/s → 0.02 m
  // per sample. Anything above 0.1 m (≈ 25 m/s) cannot be real and signals an encoder reset.
  private static final double MAX_WHEEL_DELTA_METERS_PER_SAMPLE = 0.1;
  // Max plausible gyro heading change per 250 Hz sample. Robot max yaw ~540°/s → ~2.2°/sample.
  // Anything above 20° (= 5000°/s equivalent) signals a Pigeon 2 reset/glitch after a brownout.
  private static final double MAX_GYRO_DELTA_DEG_PER_SAMPLE = 5.0;
  public static final double DRIVE_BASE_RADIUS =
      Math.max(
          Math.max(
              Math.hypot(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
              Math.hypot(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY)),
          Math.max(
              Math.hypot(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
              Math.hypot(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY)));

  // PathPlanner config constants
  private static final double ROBOT_MASS_KG = 58.0; // Measured
  private static final double ROBOT_MOI = 6.0; // Estimated kg*m^2
  private static final double WHEEL_COF = 0.9;
  private static final RobotConfig PP_CONFIG =
      new RobotConfig(
          ROBOT_MASS_KG,
          ROBOT_MOI,
          new ModuleConfig(
              TunerConstants.FrontLeft.WheelRadius,
              TunerConstants.kSpeedAt12Volts.in(MetersPerSecond),
              WHEEL_COF,
              DCMotor.getKrakenX60Foc(1)
                  .withReduction(TunerConstants.FrontLeft.DriveMotorGearRatio),
              TunerConstants.FrontLeft.SlipCurrent,
              1),
          getModuleTranslations());

  private static DriveTrainSimulationConfig mapleSimConfig = null;

  /** Returns the maple-sim drivetrain config, creating it the first time this is called. */
  public static DriveTrainSimulationConfig getMapleSimConfig() {
    if (mapleSimConfig != null) return mapleSimConfig;
    return mapleSimConfig =
        DriveTrainSimulationConfig.Default()
            .withBumperSize(Meters.of(0.8), Meters.of(0.8))
            .withRobotMass(Kilograms.of(ROBOT_MASS_KG))
            .withCustomModuleTranslations(getModuleTranslations())
            .withGyro(COTS.ofPigeon2())
            .withSwerveModule(
                new SwerveModuleSimulationConfig(
                    DCMotor.getKrakenX60Foc(1),
                    DCMotor.getKrakenX60Foc(1),
                    TunerConstants.FrontLeft.DriveMotorGearRatio,
                    TunerConstants.FrontLeft.SteerMotorGearRatio,
                    Volts.of(TunerConstants.FrontLeft.DriveFrictionVoltage),
                    Volts.of(TunerConstants.FrontLeft.SteerFrictionVoltage),
                    Meters.of(TunerConstants.FrontLeft.WheelRadius),
                    // Steer inertia for MK4i modules at the mechanism level (0.03 kg m^2)
                    KilogramSquareMeters.of(0.03),
                    WHEEL_COF));
  }

  static final Lock odometryLock = new ReentrantLock();
  private final GyroIO gyroIO;
  private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
  private final Module[] modules = new Module[4]; // FL, FR, BL, BR
  private final SysIdRoutine sysId;
  private final Alert gyroDisconnectedAlert =
      new Alert("Disconnected gyro, using kinematics as fallback.", AlertType.kError);
  private final Consumer<Pose2d> resetSimulationPoseCallBack;

  private SwerveDriveKinematics kinematics = new SwerveDriveKinematics(getModuleTranslations());
  private Rotation2d rawGyroRotation = Rotation2d.kZero;
  private SwerveModulePosition[] lastModulePositions =
      new SwerveModulePosition[] {
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition()
      };
  // Pre-allocated so we don't create new arrays every loop in the odometry update.
  private final SwerveModulePosition[] odometryModulePositions = {
    new SwerveModulePosition(),
    new SwerveModulePosition(),
    new SwerveModulePosition(),
    new SwerveModulePosition()
  };
  private final SwerveModulePosition[] moduleDeltas = {
    new SwerveModulePosition(),
    new SwerveModulePosition(),
    new SwerveModulePosition(),
    new SwerveModulePosition()
  };
  private final SwerveModuleState[] moduleStatesBuffer = {
    new SwerveModuleState(),
    new SwerveModuleState(),
    new SwerveModuleState(),
    new SwerveModuleState()
  };
  // XY trust is fairly low (0.1m) so vision can correct wheel odometry drift.
  // Heading trust is high (0.001 rad) since the Pigeon 2 is very accurate.
  private SwerveDrivePoseEstimator poseEstimator =
      new SwerveDrivePoseEstimator(
          kinematics,
          rawGyroRotation,
          lastModulePositions,
          Pose2d.kZero,
          VecBuilder.fill(0.1, 0.1, 0.001), // odometry noise (state stddevs)
          VecBuilder.fill(0.9, 0.9, 0.9)); // vision default (overridden per addVisionMeasurement)

  // NT4 publishers for the dashboard
  private final StructPublisher<Pose2d> ntPose;
  // Field2d-format publisher for Elastic — bypasses SmartDashboard Sendable framework entirely.
  private final DoubleArrayPublisher ntElasticFieldPose;
  private final double[] elasticFieldBuf = new double[3];
  private final StructArrayPublisher<SwerveModuleState> ntModuleStatesMeasured;
  private final StructArrayPublisher<SwerveModuleState> ntModuleStatesSetpoints;
  private final StructPublisher<ChassisSpeeds> ntChassisSpeedsMeasured;
  private final StructPublisher<ChassisSpeeds> ntChassisSpeedsSetpoints;
  private final StructArrayPublisher<Pose2d> ntTrajectory;
  private final StructPublisher<Pose2d> ntTrajectorySetpoint;
  private SwerveModuleState[] lastSetpointStates = new SwerveModuleState[] {};

  @AutoLogOutput(key = "SwerveStates/SetpointsOptimized")
  private SwerveModuleState[] setpointsOptimized = new SwerveModuleState[] {};

  public Drive(
      GyroIO gyroIO,
      ModuleIO flModuleIO,
      ModuleIO frModuleIO,
      ModuleIO blModuleIO,
      ModuleIO brModuleIO,
      Consumer<Pose2d> resetSimulationPoseCallBack) {
    this.gyroIO = gyroIO;
    this.resetSimulationPoseCallBack = resetSimulationPoseCallBack;
    modules[0] = new Module(flModuleIO, 0, TunerConstants.FrontLeft);
    modules[1] = new Module(frModuleIO, 1, TunerConstants.FrontRight);
    modules[2] = new Module(blModuleIO, 2, TunerConstants.BackLeft);
    modules[3] = new Module(brModuleIO, 3, TunerConstants.BackRight);

    // Usage reporting for swerve template
    HAL.report(tResourceType.kResourceType_RobotDrive, tInstances.kRobotDriveSwerve_AdvantageKit);

    // Start odometry thread
    PhoenixOdometryThread.getInstance().start();

    // Configure AutoBuilder for PathPlanner
    AutoBuilder.configure(
        this::getPose,
        this::setPose,
        this::getChassisSpeeds,
        this::runVelocity,
        new PPHolonomicDriveController(
            new PIDConstants(7.0, 0.0, 0.0), new PIDConstants(7.0, 0.0, 0.3)),
        PP_CONFIG,
        () -> DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red,
        this);
    Pathfinding.setPathfinder(new LocalADStarAK());
    // Set up NT4 publishers for the dashboard
    {
      NetworkTableInstance nt = NetworkTableInstance.getDefault();
      ntPose = nt.getStructTopic("Odometry/Robot", Pose2d.struct).publish();
      // Publish Field2d-format pose for Elastic without going through SmartDashboard Sendable.
      // Elastic recognizes SmartDashboard/Field as a Field2d source and shows it in the picker.
      var fieldTable = nt.getTable("SmartDashboard").getSubTable("Field");
      fieldTable.getStringTopic(".type").publish().set("Field2d");
      ntElasticFieldPose = fieldTable.getDoubleArrayTopic("Robot").publish();
    }
    if (Constants.currentMode == Mode.REAL) {
      NetworkTableInstance nt = NetworkTableInstance.getDefault();
      ntModuleStatesMeasured =
          nt.getStructArrayTopic("SwerveStates/Measured", SwerveModuleState.struct).publish();
      ntModuleStatesSetpoints =
          nt.getStructArrayTopic("SwerveStates/Setpoints", SwerveModuleState.struct).publish();
      ntChassisSpeedsMeasured =
          nt.getStructTopic("SwerveChassisSpeeds/Measured", ChassisSpeeds.struct).publish();
      ntChassisSpeedsSetpoints =
          nt.getStructTopic("SwerveChassisSpeeds/Setpoints", ChassisSpeeds.struct).publish();
      ntTrajectory = nt.getStructArrayTopic("Odometry/Trajectory", Pose2d.struct).publish();
      ntTrajectorySetpoint =
          nt.getStructTopic("Odometry/TrajectorySetpoint", Pose2d.struct).publish();
    } else {
      ntModuleStatesMeasured = null;
      ntModuleStatesSetpoints = null;
      ntChassisSpeedsMeasured = null;
      ntChassisSpeedsSetpoints = null;
      ntTrajectory = null;
      ntTrajectorySetpoint = null;
    }

    PathPlannerLogging.setLogActivePathCallback(
        (activePath) -> {
          Pose2d[] path = activePath.toArray(new Pose2d[0]);
          // Logger.recordOutput("Odometry/Trajectory", path);
          if (ntTrajectory != null) ntTrajectory.set(path);
        });
    PathPlannerLogging.setLogTargetPoseCallback(
        (targetPose) -> {
          // Logger.recordOutput("Odometry/TrajectorySetpoint", targetPose);
          if (ntTrajectorySetpoint != null) ntTrajectorySetpoint.set(targetPose);
        });

    // Configure SysId
    sysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                null,
                null,
                null,
                (state) -> {
                  /* Logger.recordOutput("Drive/SysIdState", state.toString()); */
                }),
            new SysIdRoutine.Mechanism(
                (voltage) -> runCharacterization(voltage.in(Volts)), null, this));
  }

  @Override
  public void periodic() {
    odometryLock.lock(); // Prevents odometry updates while reading data
    gyroIO.updateInputs(gyroInputs);
    Logger.processInputs("Drive/Gyro", gyroInputs);
    for (var module : modules) {
      module.periodic();
    }
    odometryLock.unlock();

    // Stop moving when disabled
    if (DriverStation.isDisabled()) {
      for (var module : modules) {
        module.stop();
      }
    }

    if (DriverStation.isDisabled()) {
      Logger.recordOutput("SwerveStates/Setpoints", new SwerveModuleState[] {});
      lastSetpointStates = new SwerveModuleState[] {};
      setpointsOptimized = new SwerveModuleState[] {};
    }

    // Update odometry, capped to the buffer size to avoid index out of bounds on CAN bursts.
    double[] sampleTimestamps = modules[0].getOdometryTimestamps();
    int sampleCount = Math.min(sampleTimestamps.length, Module.MAX_ODOMETRY_SAMPLES);
    outer:
    for (int i = 0; i < sampleCount; i++) {
      // Copy into pre-allocated buffers to avoid allocations and prevent aliasing issues.
      for (int moduleIndex = 0; moduleIndex < 4; moduleIndex++) {
        SwerveModulePosition src = modules[moduleIndex].getOdometryPositions()[i];
        double delta = src.distanceMeters - lastModulePositions[moduleIndex].distanceMeters;
        // Guard against TalonFX encoder resets: if a motor controller brownouts and resets its
        // encoder, the delta would be impossibly large. Advance the tracking position and skip
        // this entire sample to prevent a massive odometry jump.
        if (Math.abs(delta) > MAX_WHEEL_DELTA_METERS_PER_SAMPLE) {
          Logger.recordOutput("Drive/EncoderResetDetectedModule", moduleIndex);
          for (int m = 0; m < 4; m++) {
            SwerveModulePosition s = modules[m].getOdometryPositions()[i];
            lastModulePositions[m].distanceMeters = s.distanceMeters;
            lastModulePositions[m].angle = s.angle;
          }
          continue outer;
        }
        moduleDeltas[moduleIndex].distanceMeters = delta;
        moduleDeltas[moduleIndex].angle = src.angle;
        odometryModulePositions[moduleIndex].distanceMeters = src.distanceMeters;
        odometryModulePositions[moduleIndex].angle = src.angle;
        lastModulePositions[moduleIndex].distanceMeters = src.distanceMeters;
        lastModulePositions[moduleIndex].angle = src.angle;
      }

      // Update gyro angle
      if (gyroInputs.connected && i < gyroInputs.odometryYawPositions.length) {
        Rotation2d candidate = gyroInputs.odometryYawPositions[i];
        double gyroDeltaDeg = Math.abs(candidate.minus(rawGyroRotation).getDegrees());
        if (gyroDeltaDeg > MAX_GYRO_DELTA_DEG_PER_SAMPLE) {
          // Pigeon 2 heading jumped impossibly fast — likely a brownout glitch or reset.
          // Fall back to wheel integration for this sample and log the event.
          Logger.recordOutput("Drive/GyroJumpDegrees", gyroDeltaDeg);
          Twist2d twist = kinematics.toTwist2d(moduleDeltas);
          rawGyroRotation = rawGyroRotation.plus(new Rotation2d(twist.dtheta));
        } else {
          rawGyroRotation = candidate;
        }
      } else {
        // Gyro disconnected or queue is shorter than drive queue — use wheel integration.
        Logger.recordOutput("Drive/GyroQueueShort", true);
        Twist2d twist = kinematics.toTwist2d(moduleDeltas);
        rawGyroRotation = rawGyroRotation.plus(new Rotation2d(twist.dtheta));
      }

      poseEstimator.updateWithTime(sampleTimestamps[i], rawGyroRotation, odometryModulePositions);
    }

    // Update gyro alert
    gyroDisconnectedAlert.set(!gyroInputs.connected && Constants.currentMode != Mode.SIM);

    Pose2d pose = getPose();
    ntPose.set(pose);
    elasticFieldBuf[0] = pose.getX();
    elasticFieldBuf[1] = pose.getY();
    elasticFieldBuf[2] = pose.getRotation().getDegrees();
    ntElasticFieldPose.set(elasticFieldBuf);

    // Publish targeted dashboard data (REAL mode only)
    if (Constants.currentMode == Mode.REAL) {
      ntModuleStatesMeasured.set(getModuleStates());
      ntModuleStatesSetpoints.set(lastSetpointStates);
      ntChassisSpeedsMeasured.set(getChassisSpeeds());
    }
  }

  /**
   * Runs the drive at the desired velocity.
   *
   * @param speeds Speeds in meters/sec
   */
  public void runVelocity(ChassisSpeeds speeds) {
    // Calculate module setpoints
    ChassisSpeeds discreteSpeeds = ChassisSpeeds.discretize(speeds, 0.02);
    SwerveModuleState[] setpointStates = kinematics.toSwerveModuleStates(discreteSpeeds);
    SwerveDriveKinematics.desaturateWheelSpeeds(setpointStates, TunerConstants.kSpeedAt12Volts);

    // Log unoptimized setpoints and setpoint speeds
    Logger.recordOutput("SwerveStates/Setpoints", setpointStates);
    Logger.recordOutput("SwerveChassisSpeeds/Setpoints", discreteSpeeds);
    if (ntChassisSpeedsSetpoints != null) ntChassisSpeedsSetpoints.set(discreteSpeeds);
    lastSetpointStates = setpointStates.clone();

    // Send setpoints to modules (mutates setpointStates in place via optimize + cosineScale)
    for (int i = 0; i < 4; i++) {
      modules[i].runSetpoint(setpointStates[i]);
    }

    // Capture optimized setpoints for @AutoLogOutput
    setpointsOptimized = setpointStates.clone();
  }

  /** Runs the drive in a straight line with the specified drive output. */
  public void runCharacterization(double output) {
    for (int i = 0; i < 4; i++) {
      modules[i].runCharacterization(output);
    }
  }

  public void stop() {
    runVelocity(new ChassisSpeeds());
  }

  public void stopWithX() {
    Rotation2d[] headings = new Rotation2d[4];
    for (int i = 0; i < 4; i++) {
      headings[i] = getModuleTranslations()[i].getAngle();
    }
    kinematics.resetHeadings(headings);
    stop();
  }

  /** Returns a command to run a quasistatic test in the specified direction. */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return run(() -> runCharacterization(0.0))
        .withTimeout(1.0)
        .andThen(sysId.quasistatic(direction));
  }

  /** Returns a command to run a dynamic test in the specified direction. */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return run(() -> runCharacterization(0.0)).withTimeout(1.0).andThen(sysId.dynamic(direction));
  }

  /** Returns the module states (turn angles and drive velocities) for all of the modules. */
  @AutoLogOutput(key = "SwerveStates/Measured")
  private SwerveModuleState[] getModuleStates() {
    for (int i = 0; i < 4; i++) {
      moduleStatesBuffer[i].speedMetersPerSecond = modules[i].getVelocityMetersPerSec();
      moduleStatesBuffer[i].angle = modules[i].getAngle();
    }
    return moduleStatesBuffer;
  }

  /** Returns the module positions (turn angles and drive positions) for all of the modules. */
  private SwerveModulePosition[] getModulePositions() {
    SwerveModulePosition[] states = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      states[i] = modules[i].getPosition();
    }
    return states;
  }

  /** Returns the measured chassis speeds of the robot. */
  @AutoLogOutput(key = "SwerveChassisSpeeds/Measured")
  public ChassisSpeeds getChassisSpeeds() {
    return kinematics.toChassisSpeeds(getModuleStates());
  }

  /** Samples the pose estimator at a past timestamp for vision plausibility checks. */
  public Optional<Pose2d> samplePoseAt(double timestampSeconds) {
    return poseEstimator.sampleAt(timestampSeconds);
  }

  /** Returns the position of each module in radians. */
  public double[] getWheelRadiusCharacterizationPositions() {
    double[] values = new double[4];
    for (int i = 0; i < 4; i++) {
      values[i] = modules[i].getWheelRadiusCharacterizationPosition();
    }
    return values;
  }

  /** Returns the average velocity of the modules in rotations/sec (Phoenix native units). */
  public double getFFCharacterizationVelocity() {
    double output = 0.0;
    for (int i = 0; i < 4; i++) {
      output += modules[i].getFFCharacterizationVelocity() / 4.0;
    }
    return output;
  }

  /** Returns the current odometry pose. */
  @AutoLogOutput(key = "Odometry/Robot")
  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  /** Returns the current odometry rotation. */
  public Rotation2d getRotation() {
    return getPose().getRotation();
  }

  /** Returns the gyro pitch in degrees (positive = nose up). Used for Limelight MegaTag2. */
  public double getGyroPitchDegrees() {
    return gyroInputs.pitchDegrees;
  }

  /** Returns the gyro roll in degrees (positive = left side up). Used for Limelight MegaTag2. */
  public double getGyroRollDegrees() {
    return gyroInputs.rollDegrees;
  }

  /** Resets the current odometry pose. Also syncs the maple-sim physics world in SIM mode. */
  public void setPose(Pose2d pose) {
    poseEstimator.resetPosition(rawGyroRotation, getModulePositions(), pose);
    resetSimulationPoseCallBack.accept(pose);
  }

  /** Adds a new timestamped vision measurement. */
  public void addVisionMeasurement(
      Pose2d visionRobotPoseMeters,
      double timestampSeconds,
      Matrix<N3, N1> visionMeasurementStdDevs) {
    poseEstimator.addVisionMeasurement(
        visionRobotPoseMeters, timestampSeconds, visionMeasurementStdDevs);
  }

  /** Returns the maximum linear speed in meters per sec. */
  public double getMaxLinearSpeedMetersPerSec() {
    return TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
  }

  /** Returns the maximum angular speed in radians per sec. */
  public double getMaxAngularSpeedRadPerSec() {
    return getMaxLinearSpeedMetersPerSec() / DRIVE_BASE_RADIUS;
  }

  /** Returns an array of module translations. */
  public static Translation2d[] getModuleTranslations() {
    return new Translation2d[] {
      new Translation2d(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
      new Translation2d(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY),
      new Translation2d(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
      new Translation2d(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY)
    };
  }
}
