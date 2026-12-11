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
 * in that mode (fiducial bias learning off, odometry aim retained). If {@link LimelightTune#limelightName}, the pipeline, or the mount
 * numbers are wrong this class disables itself / reports {@link #status()} instead of crashing, and
 * every value is Dashboard-tunable without recompiling. Verify on {@code VisionTest} first.
 */
public class GroundPollenFinder extends Mechanism {

    @Config
    public static class LimelightTune {
        public static boolean enabled = true;
        /** Exact RC configuration name of the GROUND Limelight (not the turret one). */
        public static String limelightName = "Ethernet Device";
        /** Pipeline index holding the Hive Vision v2 neural detector on that Limelight. */
        public static int pipelineIndex = 1;
        public static int pollRateHz = 50;
        /** Lens height above the floor minus 1.4" (ball-centre offset), inches. */
        public static double cameraHeightIn = 14.5;
        /** Downward pitch of the optical axis from horizontal, degrees. This robot's ground Limelight sits at 60. */
        public static double cameraPitchDownDeg = 60;
        /** Forward distance from robot centre to the lens, inches. */
        public static double forwardOffsetIn = 6;
        /** Left distance from robot centre to the lens, inches (0 if centred). */
        public static double lateralLeftIn = 0;
        public static double minGroundDistIn = 4;
        public static double maxGroundDistIn = 48;
        /**
         * Chase yellow pollen only when true. Default false: tipped cells also spill their
         * staged NECTAR (Manual 10.3.1: 3 per upward cell) onto the floor, and launched nectar
         * tips the hive too - the alliance-side midline filter keeps opponent nectar out.
         */
        public static boolean yellowOnly = false;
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
    private int rejectClass = 0, rejectAngle = 0, rejectDist = 0, rejectBounds = 0, rejectMidline = 0;
    private String lastRawInfo = "";

    @Override
    public void setup() {
        if (!LimelightTune.enabled) {
            status = "disabled in Dashboard (GroundPollenFinder.LimelightTune.enabled)";
            return;
        }
        if (LimelightTune.limelightName == null) {
            status = "Limelight Name not Specified";
            return;
        }
        try {
            limelight = runtime.hardwareMap.get(Limelight3A.class, LimelightTune.limelightName);
            limelight.stop();
            limelight.pipelineSwitch(Math.max(0, LimelightTune.pipelineIndex));
            limelight.setPollRateHz(Math.max(1, LimelightTune.pollRateHz));
            limelight.start();
            limelight.reloadPipeline();
            ready = true;
            status = "ok (" + LimelightTune.limelightName + ", pipeline " + LimelightTune.pipelineIndex + ")"
                    + (TURRET_LIMELIGHT_NAME.equals(LimelightTune.limelightName)
                            ? " [single-LL mode: neural pipeline wins, turret fiducial/bias off]" : "");
        } catch (Exception e) {
            ready = false;
            limelight = null;
            status = "ground limelight '" + LimelightTune.limelightName + "' unavailable: " + e.getMessage();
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
            rejectClass = rejectAngle = rejectDist = rejectBounds = rejectMidline = 0;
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
        boolean yellow = cls.equalsIgnoreCase("yellow_pollen");
        boolean nectar = cls.toLowerCase().contains("nectar");
        if (LimelightTune.yellowOnly ? !yellow : !(yellow || nectar)) { rejectClass++; return null; }

        double txRad = Math.toRadians(dr.getTargetXDegrees()); // + = right of optical axis
        double tyRad = Math.toRadians(dr.getTargetYDegrees()); // + = up from optical axis

        double depressionRad = Math.toRadians(LimelightTune.cameraPitchDownDeg) - tyRad;
        if (depressionRad < Math.toRadians(3) || depressionRad > Math.toRadians(85)) { rejectAngle++; return null; }

        double groundDist = LimelightTune.cameraHeightIn / Math.tan(depressionRad);
        if (groundDist < LimelightTune.minGroundDistIn || groundDist > LimelightTune.maxGroundDistIn) { rejectDist++; return null; }

        double h = robot.heading();
        double fx = Math.cos(h), fy = Math.sin(h);
        double lx = -Math.sin(h), ly = Math.cos(h);
        double camX = robot.x() + LimelightTune.forwardOffsetIn * fx + LimelightTune.lateralLeftIn * lx;
        double camY = robot.y() + LimelightTune.forwardOffsetIn * fy + LimelightTune.lateralLeftIn * ly;

        // Azimuth on the ground: robot forward rotated clockwise (right) by tx.
        double azimuth = h - txRad;
        double x = camX + groundDist * Math.cos(azimuth);
        double y = camY + groundDist * Math.sin(azimuth);

        // Drop projections that land well off the 144x144 field (bad ray / wrong pitch).
        if (x < -6 || x > 150 || y < -6 || y > 150) { rejectBounds++; return null; }

        // Middle-line rule: never chase a ball across the line (see LimelightTune).
        if (!isOnRobotSide(x, y, robot)) { rejectMidline++; return null; }

        return new Pose(x, y, 0);
    }

    /** Alliance-half check only (vertical midline x). Used for aim points, which may legitimately target the other y-half. Points exactly on the line count as the far side (rejected). */
    public boolean isOnAllianceSide(double x, Pose robot) {
        if (!LimelightTune.stayOnAllianceSide) return true;
        if (robot == null) return false;
        Context.Alliance alliance = runtime == null ? null : runtime.GlobalAlliance;
        boolean robotIsBlueSide = alliance == Context.Alliance.BLUE
                || (alliance == null && robot.x() >= LimelightTune.midlineXIn);
        return robotIsBlueSide ? x > LimelightTune.midlineXIn : x < LimelightTune.midlineXIn;
    }

    /** True when ({@code x}, {@code y}) is on the robot's side of the enabled middle lines. */
    public boolean isOnRobotSide(double x, double y, Pose robot) {
        if (robot == null) return false;
        if (!isOnAllianceSide(x, robot)) return false;
        if (LimelightTune.stayOnRobotHalf) {
            boolean robotIsNorth = robot.y() >= LimelightTune.midlineYIn;
            if (robotIsNorth ? y <= LimelightTune.midlineYIn : y >= LimelightTune.midlineYIn) return false;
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

    /** Why detections were filtered this frame: "class:N angle:N dist:N bounds:N midline:N". */
    public String getRejectSummary() {
        return "class:" + rejectClass + " angle:" + rejectAngle + " dist:" + rejectDist
                + " bounds:" + rejectBounds + " midline:" + rejectMidline;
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
