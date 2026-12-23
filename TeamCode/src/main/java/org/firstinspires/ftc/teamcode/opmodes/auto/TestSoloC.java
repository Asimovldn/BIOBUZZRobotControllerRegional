package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Context;
import org.firstinspires.ftc.teamcode.util.Util;
import org.jetbrains.annotations.Nullable;

/**
 * Tip-loop test that drives DIRECTLY to the optimal intake position (14in behind cell mouth)
 * for each hive end, then runs pollen chase. This bypasses the collection-spot geometry issue.
 */
@Autonomous(name = "Test Solo C", group = "Auto")
public class TestSoloC extends Auto {

    @Override
    public String code() {
        return "TEST_C";
    }

    /** Optimal intake position: 14 inches behind the cell mouth, facing the cell. */
    private Pose intakePositionFor(String location) {
        Pose cell = Context.HiveLocations.get(poseAlliance(), location);
        if (cell == null) return null;
        boolean audience = Util.compare(location, "Audience");
        // Cell mouth is at cell.y(); intake position is 14in south (Audience) or north (Scoring)
        double y = audience ? cell.y() - 14 : cell.y() + 14;
        double heading = audience ? Math.PI / 2 : -Math.PI / 2; // face the cell
        return new Pose(cell.x(), y, heading);
    }

    @Override
    public void start() {
        boolean previous = AutoTune.endgameEnabled;
        AutoTune.endgameEnabled = false;
        super.start();
        AutoTune.endgameEnabled = previous;
        AutoTune.pollenCollectionTimeoutMs = 15000;
    }

    @Override
    protected boolean isScanEnabledForChase() {
        return false; // Disable spin-scan for all chases in this test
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

                // Drive to optimal intake position for Audience spills (14in behind Audience cell)
                driveToSearchPoseNoHiveClamp(() -> intakePositionFor("Audience")),
                // Face the cell exactly before collecting
                instant(() -> getFollower().hold(intakePositionFor("Audience"))),
                waitMs(300),
                chasePollensWithTimeout(new java.util.concurrent.atomic.AtomicInteger(), new java.util.concurrent.atomic.AtomicBoolean(), AutoTune.pollenCollectionTimeoutMs),

                // Shoot at Scoring (hive tipped once)
                shootTipBlock(),

                // Drive to optimal intake position for Scoring spills
                driveToSearchPoseNoHiveClamp(() -> intakePositionFor("Scoring")),
                instant(() -> getFollower().hold(intakePositionFor("Scoring"))),
                waitMs(300),
                chasePollensWithTimeout(new java.util.concurrent.atomic.AtomicInteger(), new java.util.concurrent.atomic.AtomicBoolean(), AutoTune.pollenCollectionTimeoutMs),

                // Shoot at Audience (hive tipped twice)
                shootTipBlock(),

                // Drive to optimal intake position for Audience spills again
                driveToSearchPoseNoHiveClamp(() -> intakePositionFor("Audience")),
                waitMs(300),
                chasePollensWithTimeout(new java.util.concurrent.atomic.AtomicInteger(), new java.util.concurrent.atomic.AtomicBoolean(), AutoTune.pollenCollectionTimeoutMs),

                // Final park
                driveToParkPose(),
                finishRoutine()
        );
    }
}