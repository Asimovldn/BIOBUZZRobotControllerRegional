package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.jetbrains.annotations.Nullable;

/**
 * Isolated ground-intake test (Test Solo C): ONLY tries to take balls in front of the robot.
 * No shooting, no tip cycle, no garden/hive spots. Spin-scans at the start pose, then
 * continuously chases/intakes the nearest visible pollen (slow final approach, max 4 by
 * possession budget), then parks.
 *
 * <p>Setup for a clean test: run with NO preloads loaded (estimate is zeroed in create()),
 * balls scattered in front of the robot within finder range. Verify on the DS telemetry:
 * {@code Pollens raw/seen}, {@code Pollen rejects}, {@code Balls carried (est.)} should climb
 * 0 -> 4 as balls disappear from the floor in the video. The 3s endgame watcher is disabled
 * for this run only (restored right after start) so it can't shoot/park over the test.
 */
@Autonomous(name = "Test Solo Red", group = "Auto")
public class TestGroundRed extends Auto {

    @Override
    public String code() {
        return "teste daora e foda";
    }

    @Override
    public void create() {
        // Pure floor-collection test: ignore any preloads assumed by startingBalls.
        estimatedBalls = 0;
    }

    @Override
    public void start() {
        boolean previous = AutoTune.endgameEnabled;
        AutoTune.endgameEnabled = false;
        super.start();
        AutoTune.endgameEnabled = previous;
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
