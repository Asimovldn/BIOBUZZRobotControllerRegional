package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Context;
import org.firstinspires.ftc.teamcode.RobotOpMode;
import org.firstinspires.ftc.teamcode.util.ResetPoses;
import org.firstinspires.ftc.teamcode.util.Util;

/**
 * P1 spin-coverage test (plan B1/B2): robot static at a marked centre point, balls placed
 * at compass points/distances around it (tape-measured, recorded in your run sheet).
 * Press A: executes ONE full spin-scan in discrete steps and logs per-heading raw/seen
 * counts to telemetry - screenshot the results string as the coverage record.
 * Drive with gamepad1 between scans to reposition for the next grid point.
 */
@TeleOp(name = "Spin Coverage Test", group = "Test")
public class SpinCoverageTest extends RobotOpMode {

    private boolean scanning = false;
    private int step = 0;
    private int settle = 0;
    private double targetHeading = 0;
    private String results = "(press A to scan)";

    @Override
    public void create() {
        follower.setPose(ResetPoses.forAlliance(ResetPoses.AUDIENCE_START, alliance == Context.Alliance.BLUE));
        if (runtime != null) runtime.pose = follower.pose();
    }

    @Override
    public void periodic() {
        if (gamepad1.aWasPressed()) {
            scanning = true;
            step = 0;
            settle = 0;
            targetHeading = follower.pose().heading();
            results = "";
        }

        if (scanning) {
            Pose cur = follower.pose();
            double err = Math.abs(Util.wrapRad(targetHeading - cur.heading()));
            if (err < Math.toRadians(12)) {
                if (++settle >= 3) {
                    settle = 0;
                    results += String.format("h%03d: raw%d seen%d | ",
                            (int) Math.toDegrees(Util.wrapRad(targetHeading)),
                            pollenFinder.getRawDetections(), pollenFinder.count());
                    step++;
                    if (step >= 12) {
                        scanning = false;
                    } else {
                        targetHeading += Math.toRadians(30);
                    }
                }
            } else {
                settle = 0;
            }
            follower.hold(new Pose(cur.x(), cur.y(), targetHeading));
        } else {
            drive(gamepad1);
        }

        telemetry.addData("Scanning", scanning + " step " + step);
        telemetry.addData("Heading deg", "%.0f", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Finder raw/seen", pollenFinder.getRawDetections() + " / " + pollenFinder.count());
        telemetry.addData("Rejects", pollenFinder.getRejectSummary());
        telemetry.addData("Scan results", results);
        telemetry.update();
    }
}
