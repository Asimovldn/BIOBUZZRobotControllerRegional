package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Context;
import org.firstinspires.ftc.teamcode.RobotOpMode;
import org.firstinspires.ftc.teamcode.systems.vision.GroundPollenFinder;
import org.firstinspires.ftc.teamcode.util.ResetPoses;

/**
 * Live auto-tuning for the ground finder geometry (pitch / height / forward / lateral).
 *
 * <p>Place pollen at the {@link #TARGETS_RED} field positions (tape-measure from the tile
 * corners; positions are in Pedro field coords, mirrored for BLUE), put the robot at the
 * audience-start tile facing the field, then open this OpMode and adjust the
 * {@code GroundLimelightTune} dashboard sliders live. The projected poses update instantly:
 * drive {@code RMS err} and the signed forward/lateral mean errors toward zero.
 *
 * <ul>
 *   <li>Mean forward error &gt; 0 (projections land too far ahead): height too large or pitch too small.</li>
 *   <li>Mean forward error &lt; 0: height too small or pitch too large.</li>
 *   <li>Mean lateral error &ne; 0 (constant sign): {@code lateralLeftIn} is off by about that amount.</li>
 *   <li>Errors grow with distance: pitch is off. Errors constant with distance: forward offset is off.</li>
 * </ul>
 *
 * <p>Driving around is allowed: errors are computed against the fixed targets from wherever
 * the (field-frame) odometry pose is, so multi-pose samples harden the fit. Robot starts at
 * the audience-start pose in field frame (same convention as Auto) - place it there facing
 * the field before INIT for representative numbers.
 */
@TeleOp(name = "Finder Calibrate", group = "Test")
public class FinderCalibrate extends RobotOpMode {

    /** Tape-measured ball positions (Pedro field coords, RED). Mirrored 180deg for BLUE. */
    private static final double[][] TARGETS_RED = {
            {59, 32},   // straight ahead of audience start, ~24in from lens
            {71, 20},   // ahead-right
            {47, 20},   // ahead-left
            {59, 44},   // farther ahead
            {35, 32},   // left
            {83, 32},   // right (x>72: midline-filtered for RED - expect unmatched on purpose)
    };

    @Override
    public void create() {
        follower.setPose(ResetPoses.forAlliance(ResetPoses.AUDIENCE_START, alliance == Context.Alliance.BLUE));
        if (runtime != null) runtime.pose = follower.pose();
    }

    @Override
    public void periodic() {
        drive(gamepad1);

        telemetry.addData("Status", pollenFinder == null ? "null" : pollenFinder.status());
        if (pollenFinder == null || !pollenFinder.isReady()) {
            telemetry.update();
            return;
        }

        telemetry.addData("Raw/seen", pollenFinder.getRawDetections() + " / " + pollenFinder.count());
        telemetry.addData("Rejects", pollenFinder.getRejectSummary());
        telemetry.addData("Tune pitch/H/fwd/lat", String.format("%.1f / %.1f / %.1f / %.1f",
                GroundPollenFinder.GroundLimelightTune.cameraPitchDownDeg,
                GroundPollenFinder.GroundLimelightTune.cameraHeightIn,
                GroundPollenFinder.GroundLimelightTune.forwardOffsetIn,
                GroundPollenFinder.GroundLimelightTune.lateralLeftIn));

        Pose robot = follower.pose();
        telemetry.addData("Robot pose", String.format("%.1f, %.1f, %.0f deg",
                robot.x(), robot.y(), Math.toDegrees(robot.heading())));

        boolean blue = alliance == Context.Alliance.BLUE;
        double fx = Math.cos(robot.heading()), fy = Math.sin(robot.heading());
        double lx = -Math.sin(robot.heading()), ly = Math.cos(robot.heading());

        double sumSq = 0, sumFwd = 0, sumLat = 0;
        int matched = 0;
        telemetry.addLine("--- projected vs tape targets ---");
        for (Pose p : pollenFinder.pollens()) {
            double bestErr = Double.MAX_VALUE;
            double bx = 0, by = 0;
            for (double[] tg : TARGETS_RED) {
                double tx = blue ? 144 - tg[0] : tg[0];
                double ty = blue ? 144 - tg[1] : tg[1];
                double e = Math.hypot(p.x() - tx, p.y() - ty);
                if (e < bestErr) { bestErr = e; bx = tx; by = ty; }
            }
            double ex = p.x() - bx, ey = p.y() - by;
            double errFwd = ex * fx + ey * fy;
            double errLat = ex * lx + ey * ly;
            sumSq += bestErr * bestErr;
            sumFwd += errFwd;
            sumLat += errLat;
            matched++;
            telemetry.addData("Ball " + matched, String.format("proj %.1f,%.1f err %.1f (fwd %+.1f lat %+.1f)",
                    p.x(), p.y(), bestErr, errFwd, errLat));
        }

        if (matched > 0) {
            telemetry.addData("RMS err (in)", "%.2f", Math.sqrt(sumSq / matched));
            telemetry.addData("Mean err fwd/lat (in)", String.format("%+.2f / %+.2f", sumFwd / matched, sumLat / matched));
        } else {
            telemetry.addData("RMS err (in)", "no filtered balls");
        }

        telemetry.update();
    }
}
