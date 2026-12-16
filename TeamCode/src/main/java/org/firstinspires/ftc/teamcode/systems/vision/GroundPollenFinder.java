package org.firstinspires.ftc.teamcode.systems.vision;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.teamcode.Context;
import org.firstinspires.ftc.teamcode.systems.hardware.core.Mechanism;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;

/**
 * Ground-pointing Limelight running Hive Vision v2 (neural detector, on-camera).
 *
 * <p>Converts {@code yellow_pollen} detections ({@code tx}/{@code ty} degrees) into field poses by
 * intersecting the camera ray with the ground plane, using the measured camera height/pitch/forward
 * offset from the Hive Vision tuning guide (height = lens height &minus; 1.4" ball-centre offset,
 * pitch ~20-30&deg; down, height 12-16").
 *
 * <p>On this robot there is a <b>single</b> Limelight ({@code "Ethernet Device"}) at 60&deg; down:
 * the finder switches it to the neural pipeline, and Turret stands down from pipeline switching
 * in that mode (fiducial bias learning off, odometry aim retained). If {@link GroundLimelightTune#limelightName}, the pipeline, or the mount
 * numbers are wrong this class disables itself / reports {@link #status()} instead of crashing, and
 * every value is Dashboard-tunable without recompiling. Verify on {@code VisionTest} first.
 */
public class GroundPollenFinder extends Mechanism {

    // NOTE: this config class was renamed from LimelightTune on purpose. FTC Dashboard persists
    // @Config values on the RC keyed by class name, and the old saved set still held
    // cameraPitchDownDeg=25 while the physical mount is 60deg down - every detection was then
    // angle-rejected. The new name orphans the stale saved values so these defaults apply on
    // deploy. Tune from the GroundLimelightTune section in the dashboard from now on.
    @Config
    public static class GroundLimelightTune {
        public static boolean enabled = true;
        /** Exact RC configuration name of the GROUND Limelight (not the turret one). */
        public static String limelightName = "Ethernet Device";
        /** Pipeline index holding the Hive Vision v2 neural detector on that Limelight. */
        public static int pipelineIndex = 1;
        public static int pollRateHz = 50;
        /** Lens height above the floor minus 1.4" (ball-centre offset), inches. */
        public static double cameraHeightIn = 7;
        /** Downward pitch of the optical axis from horizontal, degrees. This robot's ground Limelight sits at 20deg down (70deg from vertical). */
        public static double cameraPitchDownDeg = 20;
        /**
         * Forward distance from robot centre to the lens, inches. This robot's lens sits just
         * BEHIND centre (behind the intake), hence -1: the old +9 shifted every projection
         * ~10in along the heading and approaches missed balls left/right as headings changed.
         * Measure lens-to-centre with a tape and set the dashboard value to match.
         */
        public static double forwardOffsetIn = -1;
        /** Left distance from robot centre to the lens, inches (0 if centred; measure if mounted off-centre). */
        public static double lateralLeftIn = 0;
        /**
         * Closest accepted ground distance from the lens foot. Was 4in: with H=8in and pitch
         * 60deg the whole visible strip is only ~0-13in ahead of the lens, and that rejected
         * every ball in the lower half of the image (e.g. right at the intake) - raw
         * detections on the Limelight, zero filtered in code.
         */
        public static double minGroundDistIn = 0;
        /** Far projections are sensitive to pitch/height error at 20deg; cap where chase replans take over anyway. */
        public static double maxGroundDistIn = 54;
        /**
         * Yellow pollen ONLY (this team's intent): recollect the pollen that was launched at
         * the hive and spilled back to the floor on tips. Staged nectar spills too, but is
         * deliberately not chased.
         */
        public static boolean yellowOnly = true;
        /**
         * RULE: the robot cannot cross the middle line. Pollens are only accepted on the
         * robot's own side of x = {@link #midlineXIn} (its alliance half; BIOBUZZ G304 starts
         * RED in columns A-C / BLUE in D-F, i.e. either side of x=72). The chase therefore
         * never plans a segment (robot -> stop point, both on the same side) crossing x=72.
         * The y = {@link #midlineYIn} Audience/Scoring halves are crossed routinely by the
         * fixed flower paths, and searching the other hive needs it, so that filter is OFF
         * by default and purely a conservative option.
         */
        public static boolean stayOnAllianceSide = true;
        public static double midlineXIn = 72.0;
        public static boolean stayOnRobotHalf = false;
        public static double midlineYIn = 72.0;
    }

    /** Turret Limelight name in Turret.java. Sharing it would fight pipeline 0, so we refuse. */
    private static final String TURRET_LIMELIGHT_NAME = "Ethernet Device";

    private Limelight3A limelight;
    private boolean ready = false;
    private String status = "not initialised";
    private final List<Pose> pollens = new ArrayList<>();
    private int rawDetections = 0;
    private long lastFreshNs = 0;
    // Diagnostics (VisionTest): why raw detections are (not) becoming filtered pollens.
    private int rejectClass = 0, rejectAngle = 0, rejectDist = 0, rejectBounds = 0, rejectMidline = 0, rejectHalfY = 0;
    private String lastRawInfo = "";

    @Override
    public void setup() {
        if (!GroundLimelightTune.enabled) {
            status = "disabled in Dashboard (GroundPollenFinder.GroundLimelightTune.enabled)";
            return;
        }
        if (GroundLimelightTune.limelightName == null) {
            status = "Limelight Name not Specified";
            return;
        }
        try {
            limelight = runtime.hardwareMap.get(Limelight3A.class, GroundLimelightTune.limelightName);
            limelight.stop();
            limelight.pipelineSwitch(Math.max(0, GroundLimelightTune.pipelineIndex));
            limelight.setPollRateHz(Math.max(1, GroundLimelightTune.pollRateHz));
            limelight.start();
            limelight.reloadPipeline();
            ready = true;
            status = "ok (" + GroundLimelightTune.limelightName + ", pipeline " + GroundLimelightTune.pipelineIndex + ")"
                    + (TURRET_LIMELIGHT_NAME.equals(GroundLimelightTune.limelightName)
                            ? " [single-LL mode: neural pipeline wins, turret fiducial/bias off]" : "");
        } catch (Exception e) {
            ready = false;
            limelight = null;
            status = "ground limelight '" + GroundLimelightTune.limelightName + "' unavailable: " + e.getMessage();
        }
    }

    @Override
    public void periodic() {
        if (!ready || limelight == null) return;

        Pose robot = robotPose();
        if (robot == null) return;

        try {
            LLResult res = limelight.getLatestResult();
            if (res == null || !res.isValid()) {
                pollens.clear();
                rawDetections = 0;
                return;
            }

            List<LLResultTypes.DetectorResult> dets = res.getDetectorResults();
            rawDetections = dets == null ? 0 : dets.size();
            rejectClass = rejectAngle = rejectDist = rejectBounds = rejectMidline = rejectHalfY = 0;
            lastRawInfo = "";
            List<Pose> found = new ArrayList<>();
            if (dets != null) {
                int shown = 0;
                for (LLResultTypes.DetectorResult dr : dets) {
                    if (shown++ < 3) {
                        lastRawInfo += String.format("%s tx=%.1f ty=%.1f area=%.1f; ",
                                dr.getClassName(), dr.getTargetXDegrees(), dr.getTargetYDegrees(), dr.getTargetArea());
                    }
                    Pose p = toFieldPose(dr, robot);
                    if (p != null) found.add(p);
                }
            }

            found.sort(Comparator.comparingDouble(p ->
                    Math.hypot(p.x() - robot.x(), p.y() - robot.y())));
            pollens.clear();
            pollens.addAll(found);
            if (!found.isEmpty()) lastFreshNs = System.nanoTime();
        } catch (Exception e) {
            status = "ground limelight error: " + e.getMessage();
        }
    }

    /** One detector result -> ground-plane field pose, or null when filtered out (reason counted). */
    private Pose toFieldPose(LLResultTypes.DetectorResult dr, Pose robot) {
        String cls = dr.getClassName();
        if (cls == null) { rejectClass++; return null; }
        // Normalize before matching (trim/case/spaces) and fall back to classId 0 = yellow_pollen
        // in the v2 label order when the name string is empty, so a label-format quirk in the
        // JSON cannot silently reject every pollen.
        String norm = cls.trim().toLowerCase().replace(' ', '_');
        boolean yellow = norm.contains("yellow_pollen") || norm.equals("pollen")
                || (norm.isEmpty() && dr.getClassId() == 0);
        boolean nectar = norm.contains("nectar");
        if (GroundLimelightTune.yellowOnly ? !yellow : !(yellow || nectar)) { rejectClass++; return null; }

        double txRad = Math.toRadians(dr.getTargetXDegrees()); // + = right of optical axis
        double tyRad = Math.toRadians(dr.getTargetYDegrees()); // + = up from optical axis

        double depressionRad = Math.toRadians(GroundLimelightTune.cameraPitchDownDeg) - tyRad;
        if (depressionRad < Math.toRadians(3) || depressionRad > Math.toRadians(89)) { rejectAngle++; return null; }

        double groundDist = GroundLimelightTune.cameraHeightIn / Math.tan(depressionRad);
        if (groundDist < GroundLimelightTune.minGroundDistIn || groundDist > GroundLimelightTune.maxGroundDistIn) { rejectDist++; return null; }

        double h = robot.heading();
        double fx = Math.cos(h), fy = Math.sin(h);
        double lx = -Math.sin(h), ly = Math.cos(h);
        double camX = robot.x() + GroundLimelightTune.forwardOffsetIn * fx + GroundLimelightTune.lateralLeftIn * lx;
        double camY = robot.y() + GroundLimelightTune.forwardOffsetIn * fy + GroundLimelightTune.lateralLeftIn * ly;

        // Azimuth on the ground: robot forward rotated clockwise (right) by tx.
        double azimuth = h - txRad;
        double x = camX + groundDist * Math.cos(azimuth);
        double y = camY + groundDist * Math.sin(azimuth);

        // Drop projections that land well off the 144x144 field (bad ray / wrong pitch).
        // Margin is generous: a misjudged height can throw a real projection a few
        // tens of inches past a wall without the ball being fake.
        if (x < -12 || x > 156 || y < -12 || y > 156) { rejectBounds++; return null; }

        // Middle-line rules: never chase a ball across the line (see GroundLimelightTune).
        if (!isOnAllianceSide(x, robot)) { rejectMidline++; return null; }
        if (GroundLimelightTune.stayOnRobotHalf) {
            boolean robotIsNorth = robot.y() >= GroundLimelightTune.midlineYIn;
            if (robotIsNorth ? y <= GroundLimelightTune.midlineYIn : y >= GroundLimelightTune.midlineYIn) {
                rejectHalfY++;
                return null;
            }
        }

        return new Pose(x, y, 0);
    }

    /** Alliance-half check only (vertical midline x). Used for aim points, which may legitimately target the other y-half. Points exactly on the line count as the far side (rejected). */
    public boolean isOnAllianceSide(double x, Pose robot) {
        if (!GroundLimelightTune.stayOnAllianceSide) return true;
        if (robot == null) return false;
        // Side in the POSE frame (where the robot centre currently is), not the OpMode/cluster
        // alliance: Blue comp OpModes run Red poses (robot x<72 in frame) with blue clusters,
        // and keying off GlobalAlliance there would reject every ball on the robot's own side.
        boolean robotIsBlueSide = robot.x() >= GroundLimelightTune.midlineXIn;
        return robotIsBlueSide ? x > GroundLimelightTune.midlineXIn : x < GroundLimelightTune.midlineXIn;
    }

    /** True when ({@code x}, {@code y}) is on the robot's side of the enabled middle lines. */
    public boolean isOnRobotSide(double x, double y, Pose robot) {
        if (robot == null) return false;
        if (!isOnAllianceSide(x, robot)) return false;
        if (GroundLimelightTune.stayOnRobotHalf) {
            boolean robotIsNorth = robot.y() >= GroundLimelightTune.midlineYIn;
            if (robotIsNorth ? y <= GroundLimelightTune.midlineYIn : y >= GroundLimelightTune.midlineYIn) return false;
        }
        return true;
    }

    private Pose robotPose() {
        if (runtime == null) return null;
        if (runtime.follower != null) return runtime.follower.pose();
        return runtime.pose;
    }

    public boolean isReady() { return ready; }
    public String status() { return status; }

    /** Filtered pollen field poses, nearest first. Empty when nothing usable is seen. */
    public List<Pose> pollens() {
        return Collections.unmodifiableList(new ArrayList<>(pollens));
    }

    public Pose nearest() {
        return pollens.isEmpty() ? null : pollens.get(0);
    }

    public boolean hasPollen() { return !pollens.isEmpty(); }

    public boolean hasFreshPollen(double maxAgeMs) {
        return !pollens.isEmpty()
                && (System.nanoTime() - lastFreshNs) * 1e-6 <= maxAgeMs;
    }

    public int count() { return pollens.size(); }
    public int getRawDetections() { return rawDetections; }

    /** First few raw detections this frame: "class tx=.. ty=.. area=..; ..." for VisionTest diagnosis. */
    public String getLastRawInfo() { return lastRawInfo; }

    /** Why detections were filtered this frame: "class:N angle:N dist:N bounds:N midline:N halfY:N". */
    public String getRejectSummary() {
        return "class:" + rejectClass + " angle:" + rejectAngle + " dist:" + rejectDist
                + " bounds:" + rejectBounds + " midline:" + rejectMidline + " halfY:" + rejectHalfY;
    }

    public double distanceToNearest() {
        Pose robot = robotPose();
        Pose n = nearest();
        if (robot == null || n == null) return Double.NaN;
        return Math.hypot(n.x() - robot.x(), n.y() - robot.y());
    }

    public void stopLimelight() {
        try {
            if (limelight != null) limelight.stop();
        } catch (Exception ignored) {
        }
        limelight = null;
        ready = false;
    }
}
