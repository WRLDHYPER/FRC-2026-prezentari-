package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;
import java.util.Optional;
import java.util.function.Supplier;
import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants;
import frc.robot.generated.TunerConstants.TunerSwerveDrivetrain;
import frc.robot.util.LimelightHelpers;

public class CommandSwerveDrivetrain extends TunerSwerveDrivetrain implements Subsystem {

    // ---- Vision state ----
    private boolean odometrySeeded = false;
    private double lastAcceptedVisionTimestamp = 0.0;
    private static final double VISION_STALE_SECONDS = 2.0;

    private static final double MAX_VISION_SPEED_MPS = 3.0;

    // FIX: Vision runs on its own Notifier at 15 Hz instead of the 50 Hz robot loop.
    // LimelightHelpers network table reads + JSON parsing block for ~5-10ms per call.
    // Running two limelights at 50 Hz was consuming the entire 20ms loop budget.
    private static final double kVisionLoopPeriod = 1.0 / 15.0; // 15 Hz
    private Notifier m_visionNotifier = null;

    // FIX: SmartDashboard is rate-limited to 10 Hz (every 5 vision ticks).
    // Pushing 11+ values to SmartDashboard every loop serializes and sends over
    // the network synchronously, adding ~2ms per loop.
    private int m_visionTickCount = 0;
    private static final int DASHBOARD_UPDATE_TICKS = 2; // update every 2 vision ticks (~7.5 Hz)

    private static final double kSimLoopPeriod = 0.004;
    private Notifier m_simNotifier = null;
    private double m_lastSimTime;

    private static final Rotation2d kBlueAlliancePerspectiveRotation = Rotation2d.kZero;
    private static final Rotation2d kRedAlliancePerspectiveRotation = Rotation2d.k180deg;
    private boolean m_hasAppliedOperatorPerspective = false;

    private final SwerveRequest.ApplyRobotSpeeds m_pathApplyRobotSpeeds = new SwerveRequest.ApplyRobotSpeeds();

    private final SwerveRequest.SysIdSwerveTranslation m_translationCharacterization = new SwerveRequest.SysIdSwerveTranslation();
    private final SwerveRequest.SysIdSwerveSteerGains m_steerCharacterization = new SwerveRequest.SysIdSwerveSteerGains();
    private final SwerveRequest.SysIdSwerveRotation m_rotationCharacterization = new SwerveRequest.SysIdSwerveRotation();

    private final SysIdRoutine m_sysIdRoutineTranslation = new SysIdRoutine(
        new SysIdRoutine.Config(
            null, Volts.of(4), null,
            state -> SignalLogger.writeString("SysIdTranslation_State", state.toString())
        ),
        new SysIdRoutine.Mechanism(
            output -> setControl(m_translationCharacterization.withVolts(output)), null, this
        )
    );

    private final SysIdRoutine m_sysIdRoutineSteer = new SysIdRoutine(
        new SysIdRoutine.Config(
            null, Volts.of(7), null,
            state -> SignalLogger.writeString("SysIdSteer_State", state.toString())
        ),
        new SysIdRoutine.Mechanism(
            volts -> setControl(m_steerCharacterization.withVolts(volts)), null, this
        )
    );

    private final SysIdRoutine m_sysIdRoutineRotation = new SysIdRoutine(
        new SysIdRoutine.Config(
            Volts.of(Math.PI / 6).per(Second), Volts.of(Math.PI), null,
            state -> SignalLogger.writeString("SysIdRotation_State", state.toString())
        ),
        new SysIdRoutine.Mechanism(
            output -> {
                setControl(m_rotationCharacterization.withRotationalRate(output.in(Volts)));
                SignalLogger.writeDouble("Rotational_Rate", output.in(Volts));
            },
            null, this
        )
    );

    private SysIdRoutine m_sysIdRoutineToApply = m_sysIdRoutineTranslation;

    public CommandSwerveDrivetrain(
        SwerveDrivetrainConstants drivetrainConstants,
        SwerveModuleConstants<?, ?, ?>... modules
    ) {
        super(drivetrainConstants, modules);
        if (Utils.isSimulation()) startSimThread();
        configureAutoBuilder();
        startVisionThread();
    }

    public CommandSwerveDrivetrain(
        SwerveDrivetrainConstants drivetrainConstants,
        double odometryUpdateFrequency,
        SwerveModuleConstants<?, ?, ?>... modules
    ) {
        super(drivetrainConstants, odometryUpdateFrequency, modules);
        if (Utils.isSimulation()) startSimThread();
        configureAutoBuilder();
        startVisionThread();
    }

    public CommandSwerveDrivetrain(
        SwerveDrivetrainConstants drivetrainConstants,
        double odometryUpdateFrequency,
        Matrix<N3, N1> odometryStandardDeviation,
        Matrix<N3, N1> visionStandardDeviation,
        SwerveModuleConstants<?, ?, ?>... modules
    ) {
        super(drivetrainConstants, odometryUpdateFrequency, odometryStandardDeviation, visionStandardDeviation, modules);
        if (Utils.isSimulation()) startSimThread();
        configureAutoBuilder();
        startVisionThread();
    }

    // -------------------------------------------------------------------------
    // AutoBuilder
    // -------------------------------------------------------------------------

    private void configureAutoBuilder() {
        try {
            var config = RobotConfig.fromGUISettings();
            AutoBuilder.configure(
                () -> getState().Pose,
                this::resetPose,
                () -> getState().Speeds,
                (speeds, feedforwards) -> setControl(
                    m_pathApplyRobotSpeeds.withSpeeds(ChassisSpeeds.discretize(speeds, 0.020))
                        .withWheelForceFeedforwardsX(feedforwards.robotRelativeForcesXNewtons())
                        .withWheelForceFeedforwardsY(feedforwards.robotRelativeForcesYNewtons())
                ),
                new PPHolonomicDriveController(
                    new PIDConstants(7, 0, 0),
                    new PIDConstants(7, 0, 0)
                ),
                config,
                () -> DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red,
                this
            );
        } catch (Exception ex) {
            DriverStation.reportError("Failed to load PathPlanner config and configure AutoBuilder", ex.getStackTrace());
        }
    }

    // -------------------------------------------------------------------------
    // Public command/sysid API
    // -------------------------------------------------------------------------

    public Command applyRequest(Supplier<SwerveRequest> request) {
        return run(() -> this.setControl(request.get()));
    }

    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        return m_sysIdRoutineToApply.quasistatic(direction);
    }

    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return m_sysIdRoutineToApply.dynamic(direction);
    }

    // -------------------------------------------------------------------------
    // Periodic — kept as light as possible
    // -------------------------------------------------------------------------

    @Override
    public void periodic() {
        // FIX: Only call getAlliance() until the perspective has been applied once.
        // Previously this called getAlliance() every single loop iteration forever,
        // which is a DS network call. Now it short-circuits after the first apply.
        if (!m_hasAppliedOperatorPerspective || DriverStation.isDisabled()) {
            DriverStation.getAlliance().ifPresent(allianceColor -> {
                setOperatorPerspectiveForward(
                    allianceColor == Alliance.Red
                        ? kRedAlliancePerspectiveRotation
                        : kBlueAlliancePerspectiveRotation
                );
                m_hasAppliedOperatorPerspective = true;
            });
        }

        // FIX: Vision processing moved off the robot loop entirely — see startVisionThread()
    }

    // -------------------------------------------------------------------------
    // Vision thread — runs at 15 Hz off the main robot loop
    // -------------------------------------------------------------------------

    private void startVisionThread() {
        m_visionNotifier = new Notifier(this::updateVision);
        m_visionNotifier.startPeriodic(kVisionLoopPeriod);
    }

    // -------------------------------------------------------------------------
    // Sim
    // -------------------------------------------------------------------------

    private void startSimThread() {
        m_lastSimTime = Utils.getCurrentTimeSeconds();
        m_simNotifier = new Notifier(() -> {
            final double currentTime = Utils.getCurrentTimeSeconds();
            double deltaTime = currentTime - m_lastSimTime;
            m_lastSimTime = currentTime;
            updateSimState(deltaTime, RobotController.getBatteryVoltage());
        });
        m_simNotifier.startPeriodic(kSimLoopPeriod);
    }

    // -------------------------------------------------------------------------
    // Vision measurement overrides (FPGA timestamp correction)
    // -------------------------------------------------------------------------

    @Override
    public void addVisionMeasurement(Pose2d visionRobotPoseMeters, double timestampSeconds) {
        super.addVisionMeasurement(visionRobotPoseMeters, Utils.fpgaToCurrentTime(timestampSeconds));
    }

    @Override
    public void addVisionMeasurement(
        Pose2d visionRobotPoseMeters,
        double timestampSeconds,
        Matrix<N3, N1> visionMeasurementStdDevs
    ) {
        super.addVisionMeasurement(visionRobotPoseMeters, Utils.fpgaToCurrentTime(timestampSeconds), visionMeasurementStdDevs);
    }

    @Override
    public Optional<Pose2d> samplePoseAt(double timestampSeconds) {
        return super.samplePoseAt(Utils.fpgaToCurrentTime(timestampSeconds));
    }

    // -------------------------------------------------------------------------
    // Vision pipeline — called from Notifier thread at 15 Hz, NOT from periodic()
    // -------------------------------------------------------------------------

    private void updateVision() {
        if (!DriverStation.isTeleop()) return;

        var driveState = getState();
        double headingDeg = driveState.Pose.getRotation().getDegrees();
        double omega = driveState.Speeds.omegaRadiansPerSecond;
        double robotSpeed = Math.hypot(
            driveState.Speeds.vxMetersPerSecond,
            driveState.Speeds.vyMetersPerSecond
        );

        LimelightHelpers.SetRobotOrientation("limelight-one", headingDeg, 0, 0, 0, 0, 0);
        LimelightHelpers.SetRobotOrientation("limelight-two", headingDeg, 0, 0, 0, 0, 0);

        var ll1 = LimelightHelpers.getBotPoseEstimate_wpiBlue("limelight-one");
        var ll2 = LimelightHelpers.getBotPoseEstimate_wpiBlue("limelight-two");

        VisionCandidate bestCandidate = null;
        bestCandidate = evaluateLimelight(ll1, omega, robotSpeed, bestCandidate, driveState.Pose);
        bestCandidate = evaluateLimelight(ll2, omega, robotSpeed, bestCandidate, driveState.Pose);

        if (bestCandidate != null) {
            if (!odometrySeeded) {
                if (bestCandidate.tagCount >= 2 && bestCandidate.score >= 1.5) {
                    resetPose(bestCandidate.pose);
                    odometrySeeded = true;
                    lastAcceptedVisionTimestamp = Timer.getFPGATimestamp();
                }
            } else {
                double timeSinceLastVision = Timer.getFPGATimestamp() - lastAcceptedVisionTimestamp;
                boolean visionStale = timeSinceLastVision > VISION_STALE_SECONDS;

                if (visionStale && bestCandidate.tagCount >= 2 && bestCandidate.score >= 1.5) {
                    resetPose(bestCandidate.pose);
                } else {
                    addVisionMeasurement(
                        bestCandidate.pose,
                        bestCandidate.timestamp,
                        bestCandidate.stdDevs
                    );
                }

                lastAcceptedVisionTimestamp = Timer.getFPGATimestamp();
            }
        }

        // FIX: SmartDashboard writes are rate-limited to ~7.5 Hz.
        // Previously, 3 SD.put() calls ran every vision tick (was every robot loop tick).
        // NT serialization is synchronous and adds measurable overhead at high frequency.
        m_visionTickCount++;
        if (m_visionTickCount >= DASHBOARD_UPDATE_TICKS) {
            m_visionTickCount = 0;
            double timeSinceVision = Timer.getFPGATimestamp() - lastAcceptedVisionTimestamp;
            SmartDashboard.putBoolean("Vision/Accepted", bestCandidate != null);
            SmartDashboard.putBoolean("Vision/OdometrySeeded", odometrySeeded);
            SmartDashboard.putNumber("Vision/TimeSinceLastUpdate", timeSinceVision);
        }
    }

    private VisionCandidate evaluateLimelight(
        LimelightHelpers.PoseEstimate estimate,
        double omega,
        double robotSpeed,
        VisionCandidate currentBest,
        Pose2d currentPose
    ) {
        if (estimate == null || estimate.tagCount == 0) return currentBest;

        Pose2d pose = estimate.pose;

        if (!isPoseInsideField(pose)) return currentBest;
        if (Math.abs(omega) > 2.0) return currentBest;
        if (robotSpeed > MAX_VISION_SPEED_MPS) return currentBest;
        if (estimate.avgTagDist > 6.0) return currentBest;
        if (estimate.tagCount == 1 && estimate.avgTagDist > 4.0) return currentBest;

        double worstAmbiguity = getAmbiguityPenalty(estimate);

        if (estimate.tagCount == 1 && worstAmbiguity > 0.10) return currentBest;
        if (estimate.tagCount >= 2 && worstAmbiguity > 0.25) return currentBest;

        if (odometrySeeded) {
            double timeSinceLastVision = Timer.getFPGATimestamp() - lastAcceptedVisionTimestamp;
            boolean visionStale = timeSinceLastVision > VISION_STALE_SECONDS;

            Pose2d poseAtCapture = samplePoseAt(estimate.timestampSeconds)
                .orElse(currentPose);

            double distanceFromCapture =
                pose.getTranslation().getDistance(poseAtCapture.getTranslation());

            double speedBuffer = robotSpeed * 0.05;
            double maxPlausibleJump =
                (estimate.tagCount >= 2 ? 0.8 : 0.4) + speedBuffer;

            if (!visionStale && distanceFromCapture > maxPlausibleJump) return currentBest;
            if (visionStale && estimate.tagCount == 1 && distanceFromCapture > 2.0) return currentBest;
        }

        double d = estimate.avgTagDist;
        double xyStdDev = 0.005 * d * d;
        double rotStdDev = 0.01 * d * d;

        if (estimate.tagCount >= 2) {
            xyStdDev *= 0.6;
            rotStdDev *= 0.6;
        }

        if (estimate.tagCount == 1) {
            xyStdDev *= 4.0;
            rotStdDev = 9999.0;
        }

        xyStdDev = Math.max(xyStdDev, 0.02);
        rotStdDev = Math.max(rotStdDev, 0.05);

        var stdDevs = VecBuilder.fill(xyStdDev, xyStdDev, rotStdDev);

        double score =
            (estimate.tagCount * 2.0)
            - (estimate.avgTagDist * 0.4)
            - (worstAmbiguity * 3.0);

        if (currentBest == null || score > currentBest.score) {
            return new VisionCandidate(
                pose, estimate.timestampSeconds, stdDevs, score, estimate.tagCount
            );
        }

        return currentBest;
    }

    // -------------------------------------------------------------------------
    // Helpers
    // -------------------------------------------------------------------------

    private boolean isPoseInsideField(Pose2d pose) {
        return pose.getX() > 0.0
            && pose.getX() < Constants.kFieldLength
            && pose.getY() > 0.0
            && pose.getY() < Constants.kFieldWidth;
    }

    private double getAmbiguityPenalty(LimelightHelpers.PoseEstimate estimate) {
        if (estimate.rawFiducials == null || estimate.rawFiducials.length == 0)
            return 0.0;
        double worst = 0.0;
        for (var f : estimate.rawFiducials) {
            worst = Math.max(worst, f.ambiguity);
        }
        return worst;
    }

    // -------------------------------------------------------------------------
    // VisionCandidate record
    // -------------------------------------------------------------------------

    private static class VisionCandidate {
        public final Pose2d pose;
        public final double timestamp;
        public final Matrix<N3, N1> stdDevs;
        public final double score;
        public final int tagCount;

        public VisionCandidate(
            Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs, double score, int tagCount
        ) {
            this.pose = pose;
            this.timestamp = timestamp;
            this.stdDevs = stdDevs;
            this.score = score;
            this.tagCount = tagCount;
        }
    }
}