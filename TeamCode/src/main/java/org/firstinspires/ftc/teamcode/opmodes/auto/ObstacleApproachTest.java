package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Context;
import org.jetbrains.annotations.Nullable;

/**
 * P1 obstacle-route test (plan E1/E3/E4): drives the full outside corridor
 * (Audience spot -> side spot -> Scoring spot -> garden offset -> park) with NO
 * chasing/intaking/shooting. Review by video: any frame/flower/wall contact,
 * detour behaviour at corners, and min distances. Telemetry pose is the record
 * (pose at each spot arrival can be read off the video timestamps).
 * Endgame watcher disabled for this run only.
 */
@Autonomous(name = "Test Obstacles", group = "Auto")
public class ObstacleApproachTest extends Auto {

    @Override
    public String code() {
        return "OBSTACLE";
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
                driveToSearchPose(this::sideShootingSpot),
                driveToSearchPose(() -> shootingSpotFor("Scoring")),
                driveToSearchPose(() -> {
                    if (paths == null || paths.gardenPose == null) return null;
                    com.pedropathing.math.Pose g = paths.gardenPose;
                    double ox = g.x() < Context.FIELD_CENTER ? 10 : -10;
                    double oy = g.y() < Context.FIELD_CENTER ? 10 : -10;
                    return new com.pedropathing.math.Pose(g.x() + ox, g.y() + oy, g.heading());
                }),
                driveToParkPose(),
                finishRoutine()
        );
    }
}
