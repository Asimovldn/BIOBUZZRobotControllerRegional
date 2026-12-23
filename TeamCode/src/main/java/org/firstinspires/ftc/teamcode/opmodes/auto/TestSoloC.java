package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.jetbrains.annotations.Nullable;

/**
 * Tip-loop-only test (Test Solo C): runs only the pollen-chase + tip-cycle routine,
 * but STARTS WITH PRELOADS (like Solo A) so the hive tips and spills floor pollen
 * for the chase to collect. This isolates the tip loop behavior without the fixed
 * flower/garden paths.
 * <p>
 * Exercises the full tipLoopRoutine():
 * <ul>
 *   <li>Preload dwell + shoot at upward-facing cell (webcam tip parity)</li>
 *   <li>Drive to nearest hive-end shooting spot (middle tiles)</li>
 *   <li>Spin-scan &amp; collect spilled floor pollen (chasePollens)</li>
 *   <li>Garden fallback if that end found nothing (once per cycle)</li>
 *   <li>Shoot a block at the upward-facing cell</li>
 *   <li>Transit to other end via side shooting spot, collecting perimeter pollen</li>
 *   <li>Repeat until time cut or no balls found</li>
 * </ul>
 * <p>
 * Endgame watcher is disabled so the tip loop runs the full 30 s.
 * <p>
 * Telemetry to watch:
 * {@code Pollens raw/seen}, {@code Pollen rejects}, {@code Balls carried (est.)},
 * {@code Tips confirmed} (from HiveCamera dual-cell tracking).
 */
@Autonomous(name = "Test Solo C", group = "Auto")
public class TestSoloC extends Auto {

    @Override
    public String code() {
        return "TEST_C";
    }

    @Override
    public void start() {
        // Disable endgame so the tip loop runs the full match duration
        boolean previous = AutoTune.endgameEnabled;
        AutoTune.endgameEnabled = false;
        super.start();
        AutoTune.endgameEnabled = previous;
    }

    @Nullable
    @Override
    public Command routine() {
        return sequential(
                // Preload: dwell with intake on, then shoot at initial upward cell
                instant(() -> ramp.set(ramp.on())),
                setIntake(1),
                waitMs(AutoTune.preloadDwellMs),
                setIntake(0),
                shootTipBlock(),

                // Tip loop with pollen chase + tip tracking
                tipLoopRoutine(),

                // Final park (no extra shoot - endgame is disabled)
                driveToParkPose(),
                finishRoutine()
        );
    }
}