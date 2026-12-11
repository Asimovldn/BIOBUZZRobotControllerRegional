package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.jetbrains.annotations.Nullable;

@Autonomous(name = "Test Solo Red", group = "Auto")
public class TestGroundRed extends Auto {

    @Override
    public String code() {
        return "C";
    }

    @Nullable
    @Override
    public Command routine() {
        return sequential(
                // Tip loop: sweep for pollen (both hives, then garden) and shoot blocks of
                // 3-4 at the upward cell until the park reserve cuts it (endgame watcher at 3 s).
                tipLoopRoutine(),

                onlyIf(() -> flowerStageDone, parkRoutine()),
                onlyIf(() -> !flowerStageDone, parkFromScoringRoutine()),

                finishRoutine()
        );
    }
}