package frc.robot;

import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;

import static frc.robot.MatchTimer.Constants.*;

@LoggedObject
public class MatchTimer {
    public static final class Constants {
        public static enum MatchPhase {
            GOOD_LUCK,
            AUTO,
            TRANSITION,
            SHIFT1,
            SHIFT2,
            SHIFT3,
            SHIFT4,
            ENDGAME,
            GREAT_DRIVING
        }
    }

    Timer timer = new Timer();

    /** Initialize the match timer */
    public MatchTimer() {
        RobotModeTriggers.autonomous().onTrue(Commands.runOnce(() -> {
            timer.reset();
            timer.start();
        }));
        RobotModeTriggers.disabled().onTrue(Commands.runOnce(timer::stop).ignoringDisable(true));
        RobotModeTriggers.teleop().onTrue(Commands.runOnce(timer::start));
    }

    @Log
    public MatchPhase getPhase() {
        double t = timer.get();

        if (t == 0)
            return MatchPhase.GOOD_LUCK;
        if (t < 20)
            return MatchPhase.AUTO;
        if (t < 30)
            return MatchPhase.TRANSITION;
        if (t < 55)
            return MatchPhase.SHIFT1;
        if (t < 80)
            return MatchPhase.SHIFT2;
        if (t < 105)
            return MatchPhase.SHIFT3;
        if (t < 130)
            return MatchPhase.SHIFT4;
        if (t < 160)
            return MatchPhase.ENDGAME;

        return MatchPhase.GREAT_DRIVING;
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
