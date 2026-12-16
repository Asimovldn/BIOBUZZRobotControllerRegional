package org.firstinspires.ftc.teamcode.opmodes.tests;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.opmodes.auto.Auto;
import org.jetbrains.annotations.Nullable;

/**
 * P0 intake test (plan tests.txt D1/D2 + C1): ONE ball dead ahead at a tape-measured
 * distance, chase/intake only. Set {@link Tune#stopShortIn} / {@link Tune#dwellMs} from the
 * dashboard per trial (matrix sweep), place the ball at {@link Tune#ballDistanceIn} ahead
 * of the intake mouth, run, and record success (ball gone from floor AND launched/held in
 * robot - verify by video, not just estimate) + stop error. Repeat 5x per matrix cell.
 *
 * <p>Budget is forced to exactly one ball (estimate seeded at 3/4) so the chase stops after
 * the first judged pickup. Endgame watcher disabled for this run only; AutoTune values are
 * restored at stop(). Run with a charged battery (plan J3).
 */
@Autonomous(name = "Test Intake", group = "Auto")
public class IntakeTest extends Auto {

    @Config
    public static class Tune {
        /** Placed ball distance ahead of the intake mouth, inches (for your tape layout). */
        public static double ballDistanceIn = 24;
        /** Applied to AutoTune.pollenStopShortIn for this run. */
        public static double stopShortIn = 5;
        /** Applied to AutoTune.intakeDwellMs for this run. */
        public static double dwellMs = 2500;
    }

    private double prevStopShort;
    private double prevDwell;
    private boolean prevEndgame;

    @Override
    public String code() {
        return "INTAKE";
    }

    @Override
    public void create() {
        prevStopShort = AutoTune.pollenStopShortIn;
        prevDwell = AutoTune.intakeDwellMs;
        AutoTune.pollenStopShortIn = Tune.stopShortIn;
        AutoTune.intakeDwellMs = Tune.dwellMs;
        estimatedBalls = AutoTune.maxPossession - 1; // budget exactly one pickup
    }

    @Override
    public void start() {
        prevEndgame = AutoTune.endgameEnabled;
        AutoTune.endgameEnabled = false;
        super.start();
        AutoTune.endgameEnabled = prevEndgame;
    }

    @Override
    public void stop() {
        AutoTune.pollenStopShortIn = prevStopShort;
        AutoTune.intakeDwellMs = prevDwell;
        super.stop();
    }

    @Nullable
    @Override
    public Command routine() {
        return sequential(
                chasePollens(),
                setIntake(0),
                driveToParkPose(),
                finishRoutine()
        );
    }
}
