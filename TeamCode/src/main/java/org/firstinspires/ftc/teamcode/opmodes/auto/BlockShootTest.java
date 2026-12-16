package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.jetbrains.annotations.Nullable;

/**
 * P2 block-shoot test (plan G1/G2/G5): load 4 balls, drive to the Audience
 * shooting spot, fire up to 3 tip-style blocks (each gated on the estimate).
 * Record per block: balls actually launched (video), Shots telemetry, turret
 * error at feed, any faceShot robot rotation, and whether the hive tipped
 * (webcam Tips confirmed should step exactly when it does).
 * Endgame watcher disabled for this run only. Load exactly 4 balls first.
 */
@Autonomous(name = "Test Blocks", group = "Auto")
public class BlockShootTest extends Auto {

    @Override
    public String code() {
        return "BLOCKS";
    }

    @Override
    public void create() {
        estimatedBalls = AutoTune.maxPossession;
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
                driveToSearchPose(() -> shootingSpotFor("Audience")),
                onlyIf(() -> estimatedBalls >= AutoTune.tipMinBlockBalls, shootTipBlock()),
                onlyIf(() -> estimatedBalls >= AutoTune.tipMinBlockBalls, shootTipBlock()),
                onlyIf(() -> estimatedBalls >= AutoTune.tipMinBlockBalls, shootTipBlock()),
                driveToParkPose(),
                finishRoutine()
        );
    }
}
