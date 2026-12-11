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
                // Tip cycle standalone: preload dwell + first block, then per-end
                // spin/search/garden-fallback/shoot cycles until the 4s cut.
                tipLoopRoutine(),

                driveToParkPose(),
                finishRoutine()
        );
    }
}