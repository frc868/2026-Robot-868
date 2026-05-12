package frc.robot;

import java.util.Optional;

import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;

/** A utility to provide match phase and time data to the driver. */
@LoggedObject
public class MatchTimer {
    /** The timer for this utility. */
    private Timer timer = new Timer();

    /** Whether the current alliance hub is active. */
    @Log
    public final Trigger isAllianceHubActive;

    /** Initialize the match timer. */
    public MatchTimer() {
        RobotModeTriggers.autonomous().onTrue(Commands.runOnce(() -> {
            timer.reset();
            timer.start();
        }));
        RobotModeTriggers.disabled().onTrue(Commands.runOnce(timer::stop).ignoringDisable(true));
        RobotModeTriggers.teleop().onTrue(Commands.runOnce(timer::start));

        // lifted directly from WPILib 2026 docs
        isAllianceHubActive = new Trigger(() -> {
            Optional<Alliance> alliance = DriverStation.getAlliance();
            // If we have no alliance, we cannot be enabled, therefore no hub.
            if (alliance.isEmpty()) {
                return false;
            }
            // Hub is always enabled in autonomous.
            if (DriverStation.isAutonomousEnabled()) {
                return true;
            }
            // At this point, if we're not teleop enabled, there is no hub.
            if (!DriverStation.isTeleopEnabled()) {
                return false;
            }

            // We're teleop enabled, compute.
            double matchTime = DriverStation.getMatchTime();
            String gameData = DriverStation.getGameSpecificMessage();
            // If we have no game data, we cannot compute, assume hub is active, as its
            // likely early in teleop.
            if (gameData.isEmpty()) {
                return true;
            }
            boolean redInactiveFirst = false;
            switch (gameData.charAt(0)) {
                case 'R' -> redInactiveFirst = true;
                case 'B' -> redInactiveFirst = false;
                default -> {
                    // If we have invalid game data, assume hub is active.
                    return true;
                }
            }

            // Shift was is active for blue if red won auto, or red if blue won auto.
            boolean shift1Active = switch (alliance.get()) {
                case Red -> !redInactiveFirst;
                case Blue -> redInactiveFirst;
            };

            if (matchTime > 130) {
                // Transition shift, hub is active.
                return true;
            } else if (matchTime > 105) {
                // Shift 1
                return shift1Active;
            } else if (matchTime > 80) {
                // Shift 2
                return !shift1Active;
            } else if (matchTime > 55) {
                // Shift 3
                return shift1Active;
            } else if (matchTime > 30) {
                // Shift 4
                return !shift1Active;
            } else {
                // End game, hub always active.
                return true;
            }
        });
    }

    @Log
    public String getPhase() {
        double t = timer.get();

        if (t == 0)
            return "GOOD LUCK";
        if (t < 20)
            return "Auto";
        if (t < 30)
            return "Transition";
        if (t < 55)
            return "Shift 1";
        if (t < 80)
            return "Shift 2";
        if (t < 105)
            return "Shift 3";
        if (t < 130)
            return "Shift 4";
        if (t < 160)
            return "Endgame";

        return "GREAT DRIVING!";
    }

    public double getTimeToNextPhase() {
        double t = timer.get();

        if (t < 20)
            return 20 - t;
        if (t < 30)
            return 30 - t;
        if (t < 55)
            return 55 - t;
        if (t < 80)
            return 80 - t;
        if (t < 105)
            return 105 - t;
        if (t < 130)
            return 130 - t;
        if (t < 160)
            return 160 - t;

        return 0;
    }

    public String formatTime(double seconds) {
        int s = (int) Math.ceil(seconds);
        int min = s / 60;
        int sec = s % 60;
        return String.format("%d:%02d", min, sec);
    }

    @Log
    public String getFormattedTimeToNextPhase() {
        return formatTime(getTimeToNextPhase());
    }
}
