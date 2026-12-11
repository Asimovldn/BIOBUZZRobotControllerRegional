package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Context;
import org.firstinspires.ftc.teamcode.RobotOpMode;
import org.firstinspires.ftc.teamcode.util.ResetPoses;

/**
 * Bench test for the two new vision systems. Drive around with gamepad1 (RobotOpMode drivetrain):
 * <ul>
 *   <li>Webcam hive watcher: point it at an upright hive and press Y to calibrate the pitch
 *       baseline (Hive Tags tip check); tip a hive/tag card toward it and watch the pitch
 *       deviation jump past {@code HiveCamera.Tune.tippedThresholdDeg} (default 25).</li>
 *   <li>Ground Limelight: put a pollen in view and check the reported field pose against the
 *       robot pose, then fix {@code GroundPollenFinder.GroundLimelightTune} (name, pipeline, height,
 *       pitch, forward offset) until the numbers track the real ball. If Raw &gt; 0 but
 *       Filtered = 0, the Rejects line says which filter is eating every detection.</li>
 * </ul>
 * If a device is missing/misnamed its line says so instead of crashing the OpMode.
 */
@TeleOp(name = "Vision Test", group = "Test")
public class VisionTest extends RobotOpMode {

    @Override
    public void create() {
        // Field-frame pose like Auto gets, otherwise odometry sits in the raw Pinpoint frame
        // (origin at power-on spot) and the finder's field-bounds/midline filters reject balls
        // that are perfectly fine in field coordinates. Place the robot at the audience start
        // tile facing the field (mirrored for blue) before INIT for representative numbers.
        follower.setPose(ResetPoses.forAlliance(ResetPoses.AUDIENCE_START, alliance == Context.Alliance.BLUE));
        if (runtime != null) runtime.pose = follower.pose();
    }

    @Override
    public void periodic() {
        drive(gamepad1);

        if (hiveCamera != null && gamepad1.yWasPressed()) {
            hiveCamera.calibrateBaseline();
        }

        telemetry.addLine("--- Webcam hive (AprilTags) ---");
        telemetry.addData("Status", hiveCamera == null ? "null" : hiveCamera.status());
        if (hiveCamera != null && hiveCamera.isReady()) {
            telemetry.addData("Tags seen", hiveCamera.getVisibleHiveTags());
            telemetry.addData("Seen tag id", hiveCamera.getSeenTagId());
            telemetry.addData("Cluster name", hiveCamera.getLastClusterName());
            telemetry.addData("Pitch / roll deg", "%.1f / %.1f",
                    hiveCamera.getBestPitch(), hiveCamera.getBestRoll());
            telemetry.addData("Pitch dev from baseline", "%.1f (baseline %.1f)",
                    hiveCamera.getPitchDeviationDeg(),
                    org.firstinspires.ftc.teamcode.systems.vision.HiveCamera.Tune.baselinePitchDeg);
            telemetry.addData("Scorable?", hiveCamera.isScorableFrame());
            telemetry.addData("Range in", "%.1f", hiveCamera.getBestRange());
            telemetry.addData("Tipped frame / streak", hiveCamera.isTippedFrame() + " / " + hiveCamera.getTippedStreak());
            telemetry.addData("TIPPED latched / now", hiveCamera.isTippedConfirmed() + " / " + hiveCamera.isTippedNow());
            telemetry.addData("Tip events", hiveCamera.getTipCount());
            Pose aim = hiveCamera.aimPose();
            telemetry.addData("Tag aim pose", aim == null ? "none"
                    : String.format("%.1f, %.1f", aim.x(), aim.y()));
        }

        telemetry.addLine("--- Ground Limelight (Hive Vision) ---");
        telemetry.addData("Status", pollenFinder == null ? "null" : pollenFinder.status());
        if (pollenFinder != null && pollenFinder.isReady()) {
            telemetry.addData("Raw detections", pollenFinder.getRawDetections());
            telemetry.addData("Pollens filtered", pollenFinder.count());
            telemetry.addData("Last raw dets", pollenFinder.getLastRawInfo());
            telemetry.addData("Rejects", pollenFinder.getRejectSummary());
            telemetry.addData("Tune (running)", String.format("pipe=%d pitch=%.0f H=%.1f fwd=%.1f lat=%.1f dist=[%.0f,%.0f] yellowOnly=%s",
                    org.firstinspires.ftc.teamcode.systems.vision.GroundPollenFinder.GroundLimelightTune.pipelineIndex,
                    org.firstinspires.ftc.teamcode.systems.vision.GroundPollenFinder.GroundLimelightTune.cameraPitchDownDeg,
                    org.firstinspires.ftc.teamcode.systems.vision.GroundPollenFinder.GroundLimelightTune.cameraHeightIn,
                    org.firstinspires.ftc.teamcode.systems.vision.GroundPollenFinder.GroundLimelightTune.forwardOffsetIn,
                    org.firstinspires.ftc.teamcode.systems.vision.GroundPollenFinder.GroundLimelightTune.lateralLeftIn,
                    org.firstinspires.ftc.teamcode.systems.vision.GroundPollenFinder.GroundLimelightTune.minGroundDistIn,
                    org.firstinspires.ftc.teamcode.systems.vision.GroundPollenFinder.GroundLimelightTune.maxGroundDistIn,
                    org.firstinspires.ftc.teamcode.systems.vision.GroundPollenFinder.GroundLimelightTune.yellowOnly));
            Pose robot = follower.pose();
            telemetry.addData("Robot pose", String.format("%.1f, %.1f, %.0f deg",
                    robot.x(), robot.y(), Math.toDegrees(robot.heading())));
            int i = 0;
            for (Pose p : pollenFinder.pollens()) {
                if (i++ >= 5) break;
                telemetry.addData("Pollen " + i, String.format("%.1f, %.1f", p.x(), p.y()));
            }
            telemetry.addData("Nearest dist in", "%.1f", pollenFinder.distanceToNearest());
        }

        telemetry.update();
    }
}
