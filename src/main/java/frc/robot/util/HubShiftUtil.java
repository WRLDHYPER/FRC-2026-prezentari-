package frc.robot.util;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

/**
 * Tracks hub shift timing for the 2026 REBUILT game.
 *
 * FMS GAME DATA FORMAT (official, per WPILib docs):
 *   A single character sent at the START OF TELEOP:
 *     'R' = Red alliance goes inactive first (inactive in Shifts 1 & 3)
 *     'B' = Blue alliance goes inactive first (inactive in Shifts 1 & 3)
 *   The inactive-first alliance is ACTIVE in Shifts 2 & 4.
 *   Empty string = not yet received; treat hub as active (safe default).
 *
 * MATCH TIMING (DriverStation.getMatchTime() counts DOWN from 140):
 *   > 130s  → Transition shift  (both hubs active)
 *   > 105s  → Shift 1           (alternating)
 *   >  80s  → Shift 2           (alternating)
 *   >  55s  → Shift 3           (alternating)
 *   >  30s  → Shift 4           (alternating)
 *   ≤  30s  → End game          (both hubs active)
 *
 * Call update() from Robot.robotPeriodic().
 */
public class HubShiftUtil {

    public static final double RUMBLE_WARNING_SECS = 5.0;

    private static HubShiftUtil instance;

    // Whether Red is the alliance that goes inactive first in Shift 1.
    // Parsed from game data; defaults to false (treat hub as active) until received.
    private boolean redInactiveFirst = false;
    private boolean gameDataReceived = false;

    private HubShiftUtil() {}

    public static HubShiftUtil getInstance() {
        if (instance == null) instance = new HubShiftUtil();
        return instance;
    }

    // -------------------------------------------------------------------------
    // Lifecycle — call update() from robotPeriodic()
    // -------------------------------------------------------------------------

    /**
     * Call from Robot.robotPeriodic(). Reads game data and publishes to SmartDashboard.
     */
    public void update() {
        // Game data arrives at the start of teleop; poll every loop until received.
        if (!gameDataReceived) {
            String raw = DriverStation.getGameSpecificMessage();
            if (raw.length() > 0) {
                char c = raw.charAt(0);
                if (c == 'R') {
                    redInactiveFirst = true;
                    gameDataReceived = true;
                } else if (c == 'B') {
                    redInactiveFirst = false;
                    gameDataReceived = true;
                }
                // Any other character is corrupt data; keep polling.
            }
        }

        if (DriverStation.isAutonomousEnabled()) {
            publishAuto();
        } else if (DriverStation.isTeleopEnabled()) {
            publishTeleop();
        } else {
            publishDisabled();
        }
    }

    // -------------------------------------------------------------------------
    // Public accessors (for use in Triggers / commands)
    // -------------------------------------------------------------------------

    /** True if our alliance hub is currently active. */
    public boolean isHubActive() {
        Alliance alliance = DriverStation.getAlliance().orElse(null);
        if (alliance == null) return false;
        if (DriverStation.isAutonomousEnabled()) return true;
        if (!DriverStation.isTeleopEnabled()) return false;
        return computeHubActive(alliance, DriverStation.getMatchTime());
    }

    /**
     * Returns seconds until our hub next becomes active, or -1 if already
     * active or no upcoming active window exists.
     *
     * matchTime counts DOWN. Each entry in boundaries[] is the matchTime value
     * at which we transition INTO the next shift. We want the first boundary
     * that (a) we haven't crossed yet (boundary < t) and (b) whose shift is
     * active for us. Probing at (boundary - 0.001) lands just inside that shift.
     */
    /**
     * Returns seconds until our hub next becomes active, or -1 if already
     * active or no upcoming active window. Used for the rumble warning trigger.
     */
    public double getSecondsUntilNextActiveShift() {
        Alliance alliance = DriverStation.getAlliance().orElse(null);
        if (alliance == null || !DriverStation.isTeleopEnabled()) return -1;

        double t = DriverStation.getMatchTime();
        if (computeHubActive(alliance, t)) return -1;

        double[] boundaries = {105, 80, 55, 30};
        for (double boundary : boundaries) {
            if (boundary > t) continue;
            if (computeHubActive(alliance, boundary + 0.001)) {
                return t - boundary;
            }
        }
        return -1;
    }

    /**
     * Returns seconds until the current shift ends, regardless of alliance.
     * Shows how long the current hub state (active or inactive) will last.
     * Returns -1 if not in teleop.
     */
    public double getShiftTimeRemaining() {
        if (!DriverStation.isTeleopEnabled()) return -1;

        double t = DriverStation.getMatchTime();

        // Find the next boundary below t (the one we're counting down toward).
        double[] boundaries = {130, 105, 80, 55, 30};
        for (double boundary : boundaries) {
            if (t > boundary) {
                return t - boundary;
            }
        }
        // In endgame (t <= 30), show remaining match time
        return Math.max(t, 0);
    }

    /** True if FMS game data has been received this match. */
    public boolean isGameDataReceived() {
        return gameDataReceived;
    }

    /**
     * True if our alliance is "active first" — hub is active in Shifts 1 and 3
     * (i.e., we scored fewer points in auto / FMS picked us to go first).
     */
    public boolean isActiveFirst() {
        Alliance alliance = DriverStation.getAlliance().orElse(Alliance.Blue);
        // redInactiveFirst means Red is INACTIVE first → Red is NOT active first.
        // So activeFirst = !inactiveFirst for each alliance.
        return alliance == Alliance.Red ? !redInactiveFirst : redInactiveFirst;
    }

    // -------------------------------------------------------------------------
    // Core shift logic — mirrors the official WPILib example exactly
    // -------------------------------------------------------------------------

    /**
     * Computes whether our hub is active at the given match time (counting down).
     * Matches the official WPILib 2026 game data example.
     */
    private boolean computeHubActive(Alliance alliance, double matchTime) {
        if (!gameDataReceived) return true; // safe default: assume active

        // shift1Active = true means THIS alliance is active during Shift 1 (and 3).
        boolean shift1Active;
        if (alliance == Alliance.Red) {
            shift1Active = !redInactiveFirst; // Red is active in Shift 1 only if Red is NOT inactive-first
        } else {
            shift1Active = redInactiveFirst;  // Blue is active in Shift 1 only if Red IS inactive-first
        }

        if (matchTime > 130) {
            return true;            // Transition shift — both active
        } else if (matchTime > 105) {
            return shift1Active;    // Shift 1
        } else if (matchTime > 80) {
            return !shift1Active;   // Shift 2
        } else if (matchTime > 55) {
            return shift1Active;    // Shift 3
        } else if (matchTime > 30) {
            return !shift1Active;   // Shift 4
        } else {
            return true;            // End game — both active
        }
    }

    private String shiftName(double matchTime) {
        if (matchTime > 130) return "TRANSITION";
        if (matchTime > 105) return "SHIFT 1";
        if (matchTime > 80)  return "SHIFT 2";
        if (matchTime > 55)  return "SHIFT 3";
        if (matchTime > 30)  return "SHIFT 4";
        return "ENDGAME";
    }

    // -------------------------------------------------------------------------
    // Dashboard publishing
    // -------------------------------------------------------------------------

    private void publishTeleop() {
        Alliance alliance = DriverStation.getAlliance().orElse(Alliance.Blue);
        double t = DriverStation.getMatchTime();
        boolean hubActive = computeHubActive(alliance, t);
        double secsUntilNext = getShiftTimeRemaining();

        SmartDashboard.putString("Shift/Phase",              shiftName(t));
        SmartDashboard.putBoolean("Shift/HubActive",         hubActive);
        SmartDashboard.putBoolean("Shift/ActiveFirst",       isActiveFirst());
        SmartDashboard.putBoolean("Shift/GameDataReceived",  gameDataReceived);
        SmartDashboard.putNumber("Shift/MatchTimeRemaining", Math.max(t, 0));
        SmartDashboard.putNumber("Shift/ShiftTimeRemaining",  secsUntilNext);
    }

    private void publishAuto() {
        double t = Math.max(DriverStation.getMatchTime(), 0);
        SmartDashboard.putString("Shift/Phase",              "AUTO");
        SmartDashboard.putBoolean("Shift/HubActive",         true);
        SmartDashboard.putBoolean("Shift/ActiveFirst",       isActiveFirst());
        SmartDashboard.putBoolean("Shift/GameDataReceived",  gameDataReceived);
        SmartDashboard.putNumber("Shift/MatchTimeRemaining", t);
        SmartDashboard.putNumber("Shift/ShiftTimeRemaining",  -1);
    }

    private void publishDisabled() {
        SmartDashboard.putString("Shift/Phase",              "DISABLED");
        SmartDashboard.putBoolean("Shift/HubActive",         false);
        SmartDashboard.putBoolean("Shift/ActiveFirst",       isActiveFirst());
        SmartDashboard.putBoolean("Shift/GameDataReceived",  gameDataReceived);
        SmartDashboard.putNumber("Shift/MatchTimeRemaining", 0);
        SmartDashboard.putNumber("Shift/ShiftTimeRemaining",  -1);
    }
}