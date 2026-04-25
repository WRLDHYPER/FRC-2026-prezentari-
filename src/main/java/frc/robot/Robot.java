package frc.robot;

import edu.wpi.first.wpilibj.livewindow.LiveWindow;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.constants.Constants;
import frc.robot.constants.Constants.Mode;
import frc.robot.util.HubShiftUtil;
import frc.robot.util.LimelightHelpers;
import org.ironmaple.simulation.SimulatedArena;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

/** Main robot class. Handles AdvantageKit logger setup and delegates to RobotContainer. */
public class Robot extends LoggedRobot {
  private Command autonomousCommand;
  private RobotContainer robotContainer;

  public Robot() {
    // Setup 3A Limelights
    LimelightHelpers.setupPortForwardingUSB(5); // limelight-left
    LimelightHelpers.setupPortForwardingUSB(3); // limelight-right

    // Record metadata
    Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
    Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
    Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
    Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
    Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
    Logger.recordMetadata(
        "GitDirty",
        switch (BuildConstants.DIRTY) {
          case 0 -> "All changes committed";
          case 1 -> "Uncommitted changes";
          default -> "Unknown";
        });

    // Set up data receivers & replay source
    switch (Constants.currentMode) {
      case REAL:
        // Running on a real robot, publish to NT4 for live AdvantageScope monitoring.
        // WPILOGWriter disabled — uncomment to re-enable logging to storage.
        // Logger.addDataReceiver(new WPILOGWriter("/V/logs"));
        Logger.addDataReceiver(new NT4Publisher());
        break;

      case SIM:
        // Running a physics simulator, log to NT
        Logger.addDataReceiver(new NT4Publisher());
        break;

      case REPLAY:
        // Replaying a log, set up replay source
        setUseTiming(false); // Run as fast as possible
        String logPath = LogFileUtil.findReplayLog();
        Logger.setReplaySource(new WPILOGReader(logPath));
        Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
        break;
    }

    // Start AdvantageKit logger
    Logger.start();

    // Disable LiveWindow telemetry: WPILib auto-registers every TalonFX/SparkFlex/CANcoder with
    // LiveWindow, causing SmartDashboard.updateValues() to flush large NT4 payloads each cycle
    // (observed: 13ms spikes → loop overruns). Our targeted NT4 publishers in Drive.java are
    // unaffected because they bypass LiveWindow entirely.
    LiveWindow.disableAllTelemetry();

    // Instantiate RobotContainer to set up subsystems and button bindings
    robotContainer = new RobotContainer();
  }

  /** This function is called periodically during all modes. */
  @Override
  public void robotPeriodic() {
    // Run the command scheduler, which polls buttons and runs all scheduled commands
    CommandScheduler.getInstance().run();

    // Update hub shift state and publish to SmartDashboard / AdvantageKit logs
    HubShiftUtil.getInstance().update();

    // Log 3D component poses for AdvantageScope visualization
    robotContainer.updateVisualization();
  }

  /** This function is called once when the robot is disabled. */
  @Override
  public void disabledInit() {
    if (Constants.currentMode == Mode.SIM) {
      SimulatedArena.getInstance().resetFieldForAuto();
    }
  }

  /** This function is called periodically when disabled. */
  @Override
  public void disabledPeriodic() {}

  /** Runs the autonomous command selected in RobotContainer. */
  @Override
  public void autonomousInit() {
    // Mark vision as seeded so it can contribute Kalman corrections immediately.
    // PathPlanner will reset the pose to the path's starting position this cycle,
    // so there's no need to wait for a high-quality multi-tag forced reseed.
    robotContainer.notifyAutoStart();

    autonomousCommand = robotContainer.getAutonomousCommand();

    if (autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(autonomousCommand);
    }
  }

  /** This function is called periodically during autonomous. */
  @Override
  public void autonomousPeriodic() {}

  /** This function is called once when teleop is enabled. */
  @Override
  public void teleopInit() {
    // Cancel any still-running autonomous command when teleop starts
    if (autonomousCommand != null) {
      autonomousCommand.cancel();
    }
  }

  /** This function is called periodically during operator control. */
  @Override
  public void teleopPeriodic() {}

  /** This function is called once when test mode is enabled. */
  @Override
  public void testInit() {
    // Cancels all running commands at the start of test mode.
    CommandScheduler.getInstance().cancelAll();
  }

  /** This function is called periodically during test mode. */
  @Override
  public void testPeriodic() {}

  /** This function is called once when the robot is first started up. */
  @Override
  public void simulationInit() {}

  /** This function is called periodically whilst in simulation. */
  @Override
  public void simulationPeriodic() {
    if (Constants.currentMode != Mode.SIM) return;
    SimulatedArena.getInstance().simulationPeriodic();
    robotContainer.updateSimulation();
  }
}
