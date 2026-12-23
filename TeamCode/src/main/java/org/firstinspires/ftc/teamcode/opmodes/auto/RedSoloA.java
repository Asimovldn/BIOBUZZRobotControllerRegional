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

                // Garden pickup for extra 4 pollen - do this QUICKLY
                instant(() -> ramp.set(ramp.off())),
                followPath("preGarden"),
                setIntake(1),
                instant(() -> ramp.set(ramp.off())),
                followPath("toGarden"),
                waitMs(150),  // Garden dwell - collect 4 pollen
                instant(() -> estimatedBalls = Math.min(AutoTune.maxPossession,
                        estimatedBalls + AutoTune.gardenPickupBalls)),
                instant(() -> ramp.set(ramp.on())),
                followPath("backupGarden"),
                setIntake(1),
                instant(() -> ramp.set(ramp.off())),
                followPath("toGarden"),

                // Tip loop starts immediately with 4 garden balls - will shoot first volley then collect more
                tipLoopRoutine(),

                // Dynamic park from wherever the cycle ended
                driveToParkPose(),
                stopSpinUnlessKept(),
                setIntake(0)
        );
    }
}