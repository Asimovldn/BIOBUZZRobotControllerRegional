package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.jetbrains.annotations.Nullable;

@Autonomous(name = "Red Solo A", group = "Auto")
public class RedSoloA extends Auto {

    @Override
    public String code() {
        return "A";
    }

    @Nullable
    @Override
    public Command routine() {
        return sequential(
                instant(() -> ramp.set(ramp.off())),
                waitMs(20),
                spin(true),
                shoot(),
                stopSpinUnlessKept(),

                flowerRoutine("Audience"),

                instant(() -> {
                    autoSpin = true;
                }),
                setIntake(1),
                instant(() -> ramp.set(ramp.on())),
                followPath("toScoring", AutoTune.longPathTimeoutMs, AutoTune.handoffToleranceIn),
                shoot(AutoTune.shootMs + AutoTune.finalExtraFeedMs),
                stopSpinUnlessKept(),

                instant(() -> ramp.set(ramp.on())),
                setIntake(-1),
                waitMs(120),
                setIntake(0),

                flowerRoutine("Scoring"),

                setIntake(1),
                waitMs(300),
                spin(true),
                shoot(AutoTune.shootMs + AutoTune.finalExtraFeedMs),
                setIntake(1),
                stopSpinUnlessKept(),

                followPath("backupScoring"),

                // Tip loop: sweep for pollen (both hives, then garden) and shoot blocks of
                // 3-4 at the upward cell until the park reserve cuts it (endgame watcher at 3 s).
                tipLoopRoutine(),

                // Dynamic park from wherever the loop ended (fixed ParkPose path assumes
                // the robot is still at the scoring flower).
                driveToParkPose(),
                shoot(AutoTune.finalExtraFeedMs),
                stopSpinUnlessKept(),
                setIntake(0)
        );
    }
}