package frc.robot.util;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

/**
 * Tracks hub shift timing for the 2026 game.
 *
 * The 140-second teleop is divided into six shifts:
 *   Shift 1: [  0,  10)s
 *   Shift 2: [ 10,  35)s
 *   Shift 3: [ 35,  60)s
 *   Shift 4: [ 60,  85)s
 *   Shift 5: [ 85, 110)s
 *   Shift 6: [110, 140]s  (endgame)
 *
 * The alliance that LOST auto is "active first" and follows the active schedule.
 * The alliance that WON auto goes second and follows the inactive schedule.
 *
 * Active schedule   (lost auto / active first): T  T  F  T  F  T
 * Inactive schedule (won auto  / active second): T  F  T  F  T  T
 *
 * Game data format: FMS sends the winning alliance as "Red" or "Blue".
 *   Update parseGameData() if the actual FMS format differs.
 *
 * Call teleopStart() from Robot.teleopInit().
 * Call update()      from Robot.robotPeriodic().
 */
public class HubShiftUtil {

    // Teleop shift boundary timestamps (seconds elapsed since teleop start)
    private static final double[] SHIFT_BOUNDARIES = {0, 10, 35, 60, 85, 110, 140};
    private static final int NUM_SHIFTS = SHIFT_BOUNDARIES.length - 1; // 6

    private static final double TELEOP_DURATION = 140.0;

    // Display names for each shift index (0=Transition, 1-4=Shift 1-4, 5=Endgame)
    private static final String[] SHIFT_NAMES = {
        "TRANSITION", "SHIFT 1", "SHIFT 2", "SHIFT 3", "SHIFT 4", "ENDGAME"
    };

    // Shifts that are active for each schedule (index = shift index 0-5)
    private static final boolean[] ACTIVE_SCHEDULE   = {true,  true,  false, true,  false, true};
    private static final boolean[] INACTIVE_SCHEDULE = {true,  false, true,  false, true,  true};

    // Seconds before next active shift at which the controller starts rumbling
    public static final double RUMBLE_WARNING_SECS = 5.0;

    // ---- State ----
    private static HubShiftUtil instance;

    private final Timer teleopTimer = new Timer();
    private boolean teleopActive = false;

    private boolean activeFirst = false;
    private boolean[] schedule = INACTIVE_SCHEDULE;

    private HubShiftUtil() {}

    public static HubShiftUtil getInstance() {
        if (instance == null) instance = new HubShiftUtil();
        return instance;
    }

    // -------------------------------------------------------------------------
    // Lifecycle
    // -------------------------------------------------------------------------

    /** Call from Robot.teleopInit(). Resets the timer and reads FMS game data. */
    public void teleopStart() {
        teleopTimer.reset();
        teleopTimer.start();
        teleopActive = true;
        parseGameData();
    }

    /** Call from Robot.robotPeriodic(). Publishes all shift data to SmartDashboard. */
    public void update() {
        if (DriverStation.isAutonomousEnabled()) {
            publishAuto();
        } else if (DriverStation.isTeleopEnabled()) {
            publishTeleop();
        } else {
            publishDisabled();
        }
    }

    // -------------------------------------------------------------------------
    // Public accessors (for use in Triggers)
    // -------------------------------------------------------------------------

    /**
     * Returns the number of seconds until the next active shift begins,
     * or -1 if the hub is already active or there is no upcoming active shift.
     */
    public double getSecondsUntilNextActiveShift() {
        if (!teleopActive) return -1;
        double elapsed = clampedElapsed();
        int idx = shiftIndexAt(elapsed);
        return secsUntilNextActive(elapsed, idx, schedule[idx]);
    }

    /** True if our hub is currently active. */
    public boolean isHubActive() {
        if (!teleopActive) return false;
        return schedule[shiftIndexAt(clampedElapsed())];
    }

    /** True if our alliance is the "active first" alliance (i.e., we lost auto). */
    public boolean isActiveFirst() {
        return activeFirst;
    }

    // -------------------------------------------------------------------------
    // Dashboard publishing
    // -------------------------------------------------------------------------

    private void publishTeleop() {
        double elapsed = clampedElapsed();
        int idx = shiftIndexAt(elapsed);
        boolean hubActive = schedule[idx];
        double shiftTimeRemaining = SHIFT_BOUNDARIES[idx + 1] - elapsed;
        double matchTimeRemaining = TELEOP_DURATION - elapsed;
        double secsUntilNext = secsUntilNextActive(elapsed, idx, hubActive);

        SmartDashboard.putString("Shift/Phase",             SHIFT_NAMES[idx]);
        SmartDashboard.putNumber("Shift/CurrentShift",      idx + 1);
        SmartDashboard.putBoolean("Shift/HubActive",        hubActive);
        SmartDashboard.putBoolean("Shift/ActiveFirst",      activeFirst);
        SmartDashboard.putNumber("Shift/MatchTimeRemaining", matchTimeRemaining);
        SmartDashboard.putNumber("Shift/ShiftTimeRemaining", shiftTimeRemaining);
        SmartDashboard.putNumber("Shift/NextActiveShiftIn",  secsUntilNext);
    }

    private void publishAuto() {
        double matchTime = Math.max(DriverStation.getMatchTime(), 0);
        SmartDashboard.putString("Shift/Phase",             "AUTO");
        SmartDashboard.putNumber("Shift/CurrentShift",      0);
        SmartDashboard.putBoolean("Shift/HubActive",        true);
        SmartDashboard.putBoolean("Shift/ActiveFirst",      activeFirst);
        SmartDashboard.putNumber("Shift/MatchTimeRemaining", matchTime);
        SmartDashboard.putNumber("Shift/ShiftTimeRemaining", matchTime);
        SmartDashboard.putNumber("Shift/NextActiveShiftIn",  -1);
    }

    private void publishDisabled() {
        SmartDashboard.putString("Shift/Phase",             "DISABLED");
        SmartDashboard.putNumber("Shift/CurrentShift",      0);
        SmartDashboard.putBoolean("Shift/HubActive",        false);
        SmartDashboard.putBoolean("Shift/ActiveFirst",      activeFirst);
        SmartDashboard.putNumber("Shift/MatchTimeRemaining", 0);
        SmartDashboard.putNumber("Shift/ShiftTimeRemaining", 0);
        SmartDashboard.putNumber("Shift/NextActiveShiftIn",  -1);
    }

    // -------------------------------------------------------------------------
    // Internal helpers
    // -------------------------------------------------------------------------

    /**
     * Parses FMS game data to determine shift schedule.
     * The alliance that LOST auto is "active first" and uses ACTIVE_SCHEDULE.
     * Expected format: "Red" or "Blue" (case-insensitive) indicating who WON auto.
     * Update this method if the actual FMS message format differs.
     */
    private void parseGameData() {
        String raw = DriverStation.getGameSpecificMessage();
        Alliance us = DriverStation.getAlliance().orElse(Alliance.Blue);

        boolean weWonAuto;
        if (raw.toLowerCase().contains("red")) {
            weWonAuto = (us == Alliance.Red);
        } else if (raw.toLowerCase().contains("blue")) {
            weWonAuto = (us == Alliance.Blue);
        } else {
            // No usable game data (practice match, simulation, etc.)
            weWonAuto = false;
        }

        // Loser of auto goes first (active first)
        activeFirst = !weWonAuto;
        schedule = activeFirst ? ACTIVE_SCHEDULE : INACTIVE_SCHEDULE;
    }

    private double clampedElapsed() {
        return Math.min(teleopTimer.get(), TELEOP_DURATION);
    }

    private int shiftIndexAt(double elapsed) {
        for (int i = 0; i < NUM_SHIFTS - 1; i++) {
            if (elapsed < SHIFT_BOUNDARIES[i + 1]) return i;
        }
        return NUM_SHIFTS - 1;
    }

    /**
     * Seconds until the next shift where the hub is active, from the current
     * elapsed time. Returns -1 if already active or no future active shift exists.
     */
    private double secsUntilNextActive(double elapsed, int currentIdx, boolean currentlyActive) {
        if (currentlyActive) return -1;
        for (int i = currentIdx + 1; i < NUM_SHIFTS; i++) {
            if (schedule[i]) {
                return SHIFT_BOUNDARIES[i] - elapsed;
            }
        }
        return -1;
    }
}
