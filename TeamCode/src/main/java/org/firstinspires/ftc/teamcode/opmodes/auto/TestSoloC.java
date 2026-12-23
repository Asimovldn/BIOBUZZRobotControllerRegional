package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.jetbrains.annotations.Nullable;

/**
 * Simplified tip-loop test: hardcoded sequence to verify pollen chase + tip tracking.
 * <ol>
 *   <li>Preload: shoot 4 at initial upward cell (Audience)</li>
 *   <li>Drive to Audience pollen spot (8in from frame), collect spilled pollen</li>
 *   <li>Shoot at Scoring (hive tipped once)</li>
 *   <li>Drive to Scoring pollen spot, collect spilled pollen</li>
 *   <li>Shoot at Audience (hive tipped twice)</li>
 *   <li>Repeat until time expires</li>
 * </ol>
 * Uses longer timeouts for pollen collection.
 */
@Autonomous(name = "Test Solo C", group = "Auto")
public class TestSoloC extends Auto {

    @Override
    public String code() {
        return "TEST_C";
    }

    @Override
    public void start() {
        boolean previous = AutoTune.endgameEnabled;
        AutoTune.endgameEnabled = false;
        super.start();
        AutoTune.endgameEnabled = previous;
        AutoTune.pollenCollectionTimeoutMs = 15000;
    }

    @Nullable
    @Override
    public Command routine() {
        return sequential(
                // Preload: shoot at initial upward cell (Audience)
                instant(() -> ramp.set(ramp.on())),
                setIntake(1),
                waitMs(AutoTune.preloadDwellMs),
                setIntake(0),
                shootTipBlock(),

                // Collect Audience spills (from first tip)
                driveToSearchPoseNoHiveClamp(() -> pollenCollectionSpotFor("Audience")),
                chasePollensWithTimeout(new java.util.concurrent.atomic.AtomicInteger(), new java.util.concurrent.atomic.AtomicBoolean(), AutoTune.pollenCollectionTimeoutMs),

                // Shoot at Scoring (hive tipped once)
                shootTipBlock(),

                // Collect Scoring spills
                driveToSearchPoseNoHiveClamp(() -> pollenCollectionSpotFor("Scoring")),
                chasePollensWithTimeout(new java.util.concurrent.atomic.AtomicInteger(), new java.util.concurrent.atomic.AtomicBoolean(), AutoTune.pollenCollectionTimeoutMs),

                // Shoot at Audience (hive tipped twice)
                shootTipBlock(),

                // Collect Audience spills again
                driveToSearchPoseNoHiveClamp(() -> pollenCollectionSpotFor("Audience")),
                chasePollensWithTimeout(new java.util.concurrent.atomic.AtomicInteger(), new java.util.concurrent.atomic.AtomicBoolean(), AutoTune.pollenCollectionTimeoutMs),

                // Final park
                driveToParkPose(),
                finishRoutine()
        );
    }
}