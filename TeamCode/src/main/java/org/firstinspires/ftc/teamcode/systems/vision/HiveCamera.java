package org.firstinspires.ftc.teamcode.systems.vision;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Context;
import org.firstinspires.ftc.teamcode.systems.hardware.core.Mechanism;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterMetadata;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.lang.reflect.Method;
import java.util.List;

/**
 * Webcam AprilTag watcher for the hive.
 *
 * <p>Implements the Hive Tags rules (hivevisionftc.github.io/HiveVisionDocs/hivetags):
 * a cluster is <b>scorable</b> when its name matches the alliance (R/B) and its roll is within
 * the roll limit (upside-down cells are dropped). The <b>tip check</b> reads the nearest hive
 * cell's {@code pitch}: the cluster sits on the underside of a cell, so pitch moves when the
 * cell tips. {@code tipped = |pitch - baseline| > threshold}, where the baseline is the pitch
 * with a cell upright/at rest (calibrate with {@code VisionTest} Y, threshold default 25&deg;).
 *
 * <p>Missing/misnamed webcam never crashes an OpMode: the watcher disables itself and reports
 * {@link #status()} instead. All names/thresholds are Dashboard-tunable ({@code @Config}).
 */
public class HiveCamera extends Mechanism {

    @Config
    public static class Tune {
        public static boolean enabled = true;
        /** Exact RC configuration name of the webcam. */
        public static String webcamName = "Webcam 1";
        /** Hive tag id range (Context.TagFamilies: four clusters of 4, ids 30-45). */
        public static int minHiveTagId = 30;
        public static int maxHiveTagId = 45;
        /** Accept any tag-cluster detection (the hive clusters ship as clusters in SDK 12). */
        public static boolean acceptAnyCluster = true;
        /** If non-empty, a cluster is only accepted when its library name contains this (case-insensitive). */
        public static String hiveClusterContains = "";
        /** Pitch (deg) of the nearest cell with the hive upright/at rest. Calibrate on the robot (VisionTest Y). */
        public static double baselinePitchDeg = 0;
        /** Lock the baseline from the first hive sighting of the OpMode (hive is upright at match start). */
        public static boolean autoCalibrateBaseline = true;
        /** Set by a manual calibrate (VisionTest Y); auto-calibration never overwrites a manual baseline. */
        public static boolean baselineLockedByUser = false;
        /** |pitch - baseline| beyond this (deg) counts as tipped. Hive Tags default: 25. */
        public static double tippedThresholdDeg = 25;
        /** Scorable requires |roll| within this (deg); cells outside it are upside down. Hive Tags default: 90. */
        public static double maxScorableRollDeg = 90;
        /** Scorable requires the cluster name to match the alliance letter (R/B), per Hive Tags. */
        public static boolean allianceScorable = true;
        /** Consecutive tipped frames required before the tipped state latches for the rest of the match. */
        public static int confirmFrames = 5;
        /** AprilTag decimation: 1 = best range/slowest, 3 = default/fastest. */
        public static int decimation = 2;
        /** Stream the webcam preview to the Driver Station. Off saves Control Hub CPU/bandwidth in matches. */
        public static boolean liveView = false;
        // Webcam extrinsics from robot centre, inches/degrees. Only used for the tag-derived aim
        // point (AutoTune.tippedAimMode == 1); the tipped yes/no decision does not need them.
        public static double camForwardIn = 0;
        public static double camLeftIn = 0;
        /** Optical-axis yaw from robot forward, degrees. Positive = turned right (clockwise). Body-mounted only. */
        public static double camYawRightDeg = 0;
        // Webcam turret correction (RobotOpMode.applyWebcamCorrection): blend the SOTM turret
        // command toward the goal tags' bearing by this gain, clamped to maxCorrectionDeg.
        // 0 disables. Calibrate gain up from ~0.3 if corrections look timid, down if jittery.
        public static double correctionGain = 0.6;
        public static double maxCorrectionDeg = 15;
        /** True if the webcam rides on the turret (rotates with it); false if body-mounted. This robot: turret-mounted. */
        public static boolean webcamOnTurret = true;
        // Correction cluster alliance always follows the OpMode alliance (allianceForOpMode):
        // Blue comp OpModes carry BLUE here while running RED poses (poseAlliance RED) -
        // no dashboard setting, nothing to touch during auto.
    }

    private AprilTagProcessor processor;
    private VisionPortal portal;

    private boolean ready = false;
    private String status = "not initialised";
    private boolean tippedLatched = false;
    private boolean tippedFrame = false;
    private int tippedStreak = 0;
    // Dual-cell tip tracking. Each hive cell (Audience/Scoring, plus an unknown-cell
    // bucket) keeps its own first-sighting pitch baseline and which hive orientation
    // ("up cell") that baseline represented when first seen. Every frame maps the
    // visible cell to a single observed up-cell value; one shared debounce counts a
    // change as one tip event. That way switching between the south-facing Audience
    // cell and the north-facing Scoring cell never looks like a tip, and seeing both
    // cells flip on the same tip still counts once.
    private static final int CELL_UNKNOWN = 2;
    private final double[] cellBaselinePitch = {Double.NaN, Double.NaN, Double.NaN};
    private final int[] cellBaselineUpCell = {0, 0, 0};
    private final boolean[] cellBaselineSet = {false, false, false};
    private boolean orientationInitialized = false;
    // 0 = Audience cell up (match start), 1 = Scoring cell up (hive tipped odd times).
    private int confirmedUpCell = 0;
    private int rawUpCell = 0;
    private int rawUpStreak = 0;
    private int tipCount = 0;
    private boolean baselineLockedThisRun = false;
    private int bestCellIndex = CELL_UNKNOWN;
    private int visibleHiveTags = 0;
    private int seenTagId = -1;
    private double lastTiltDeg = Double.NaN;
    private double bestPitch = Double.NaN;
    private double bestRoll = Double.NaN;
    private double bestRange = Double.NaN;
    private String lastClusterName = "";
    // Goal-cluster bearing for turret correction (fresh once per changed camera frame).
    private double goalBearingRightDeg = Double.NaN;
    private double goalRangeIn = Double.NaN;
    private String lastGoalKey = "";
    private boolean goalFresh = false;
    private Pose tagAimPose = null;
    private Pose scorableAimPose = null;
    private boolean scorableFrame = false;
    private long lastSeenNs = 0;
    private final ElapsedTime seenTimer = new ElapsedTime();
    private final ElapsedTime scorableTimer = new ElapsedTime();

    @Override
    public void setup() {
        if (!Tune.enabled) {
            status = "disabled in Dashboard (HiveCamera.Tune.enabled)";
            return;
        }
        try {
            processor = new AprilTagProcessor.Builder()
                    .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                    .build();
            processor.setDecimation(Math.max(1, Math.min(3, Tune.decimation)));
            portal = new VisionPortal.Builder()
                    .setCamera(runtime.hardwareMap.get(WebcamName.class, Tune.webcamName))
                    .enableLiveView(Tune.liveView)
                    .addProcessor(processor)
                    .build();
            ready = true;
            status = "ok (" + Tune.webcamName + ")";
            seenTimer.reset();
        } catch (Exception e) {
            ready = false;
            status = "webcam '" + Tune.webcamName + "' unavailable: " + e.getMessage();
            closePortal();
        }
    }

    @Override
    public void periodic() {
        if (!ready || processor == null) return;

        try {
            List<AprilTagDetection> detections = processor.getDetections();
            visibleHiveTags = 0;
            scorableFrame = false;

            AprilTagDetection best = null;
            AprilTagDetection bestScorable = null;
            AprilTagDetection bestGoal = null;
            // Tip check follows whichever hive cell is visible (the two cells face opposite
            // directions, so normally only one is in view), tracked independently per cell.
            AprilTagDetection tipDet = null;
            int tipCell = -1;
            double bestTilt = Double.NaN;
            bestCellIndex = CELL_UNKNOWN;
            lastClusterName = "";
            goalFresh = false;
            int[] goalIds = null;
            if (runtime != null && runtime.GlobalAlliance != null && runtime.location != null) {
                // Cluster alliance = OpMode alliance (Blue comp OpModes: BLUE clusters on RED poses).
                goalIds = Context.TagFamilies.get(runtime.GlobalAlliance, runtime.location);
            }

            for (AprilTagDetection d : detections) {
                if (d == null || d.ftcPose == null) continue;

                boolean hiveTag;
                if (d instanceof AprilTagSingleDetection) {
                    int id = ((AprilTagSingleDetection) d).id;
                    hiveTag = id >= Tune.minHiveTagId && id <= Tune.maxHiveTagId;
                } else if (d instanceof AprilTagClusterDetection) {
                    AprilTagClusterDetection c = (AprilTagClusterDetection) d;
                    String name = c.metadata == null ? "" : String.valueOf(c.metadata.name);
                    lastClusterName = name;
                    hiveTag = Tune.acceptAnyCluster
                            || (Tune.hiveClusterContains != null && !Tune.hiveClusterContains.isEmpty()
                                    && name.toLowerCase().contains(Tune.hiveClusterContains.toLowerCase()));
                } else {
                    hiveTag = false;
                }
                if (!hiveTag) continue;

                int cell = identifyCell(d);
                if (cell == -2) continue; // identifiable as the OTHER alliance's hive tags

                visibleHiveTags++;
                double tilt = Math.hypot(d.ftcPose.pitch, d.ftcPose.roll);
                if (best == null || d.ftcPose.range < best.ftcPose.range) {
                    best = d;
                    bestTilt = tilt;
                    bestCellIndex = cell == 0 ? 0 : cell == 1 ? 1 : CELL_UNKNOWN;
                }
                // Tip check follows the nearest visible cell, whichever it is (Audience or
                // Scoring); per-cell baselines keep the two cells distinct.
                if (tipDet == null || d.ftcPose.range < tipDet.ftcPose.range) {
                    tipDet = d;
                    tipCell = cell;
                }
                if (isScorable(d) && (bestScorable == null || d.ftcPose.range < bestScorable.ftcPose.range)) {
                    bestScorable = d;
                }
                boolean isGoal = d instanceof AprilTagClusterDetection;
                if (!isGoal && goalIds != null && d instanceof AprilTagSingleDetection) {
                    int id = ((AprilTagSingleDetection) d).id;
                    for (int gid : goalIds) {
                        if (gid == id) { isGoal = true; break; }
                    }
                }
                if (isGoal && (bestGoal == null || d.ftcPose.range < bestGoal.ftcPose.range)) {
                    bestGoal = d;
                }
            }

            if (best == null) {
                tippedStreak = 0;
                tippedFrame = false;
                return;
            }
            if (tipDet == null) {
                // No hive cell identified this frame: hold the tip state machine.
                tippedFrame = false;
            }

            lastSeenNs = System.nanoTime();
            seenTimer.reset();
            lastTiltDeg = bestTilt;
            bestPitch = best.ftcPose.pitch;
            bestRoll = best.ftcPose.roll;
            bestRange = best.ftcPose.range;
            seenTagId = best instanceof AprilTagSingleDetection
                    ? ((AprilTagSingleDetection) best).id : -2;

            // Goal-cluster bearing (right +) for turret correction. Fresh once per changed
            // camera frame so aim loops consuming faster than the camera don't reuse it.
            if (bestGoal != null) {
                double bearing = Math.toDegrees(Math.atan2(bestGoal.ftcPose.x, bestGoal.ftcPose.y));
                String key = bestGoal instanceof AprilTagSingleDetection
                        ? "s" + ((AprilTagSingleDetection) bestGoal).id : "c" + lastClusterName;
                boolean changed = !key.equals(lastGoalKey) || Double.isNaN(goalBearingRightDeg)
                        || Math.abs(bearing - goalBearingRightDeg) > 0.25
                        || Math.abs(bestGoal.ftcPose.range - goalRangeIn) > 1.0;
                goalBearingRightDeg = bearing;
                goalRangeIn = bestGoal.ftcPose.range;
                lastGoalKey = key;
                if (changed) goalFresh = true;
            } else {
                goalBearingRightDeg = Double.NaN;
                goalRangeIn = Double.NaN;
                lastGoalKey = "";
            }

            if (tipDet != null) {
                double tipPitch = tipDet.ftcPose.pitch;
                int idx = tipCell == 0 ? 0 : tipCell == 1 ? 1 : CELL_UNKNOWN;

                if (!cellBaselineSet[idx]) {
                    if (Tune.baselineLockedByUser || !Tune.autoCalibrateBaseline) {
                        // Manual/fixed baseline: Hive Tags semantics - pitch at baseline means
                        // THIS cell is the up cell (Audience cell 0, Scoring cell 1).
                        cellBaselinePitch[idx] = Tune.baselinePitchDeg;
                        cellBaselineUpCell[idx] = idx == 0 ? 0 : idx == 1 ? 1 : 0;
                    } else {
                        // Auto baseline: capture this cell's first sighting. The first-ever cell
                        // sighting assumes match-start Audience-up orientation; any later cell
                        // first sighting is aligned to the already-confirmed orientation so
                        // switching cells between tips never reads as a flip.
                        if (!orientationInitialized) {
                            orientationInitialized = true;
                            confirmedUpCell = 0;
                            rawUpCell = 0;
                            rawUpStreak = 0;
                        }
                        cellBaselinePitch[idx] = tipPitch;
                        cellBaselineUpCell[idx] = confirmedUpCell;
                        if (!baselineLockedThisRun) {
                            Tune.baselinePitchDeg = tipPitch;
                            baselineLockedThisRun = true;
                        }
                    }
                    cellBaselineSet[idx] = true;
                }

                // Hive Tags tip check: this cell's pitch vs its own baseline. Map both cells
                // onto one observed up-cell value (0 = Audience up, 1 = Scoring up).
                boolean atBaseline = Math.abs(tipPitch - cellBaselinePitch[idx]) <= Tune.tippedThresholdDeg;
                int observedUpCell = atBaseline ? cellBaselineUpCell[idx] : 1 - cellBaselineUpCell[idx];
                tippedFrame = observedUpCell == 1;

                if (tippedFrame) {
                    tippedStreak++;
                    if (tippedStreak >= Math.max(1, Tune.confirmFrames)) tippedLatched = true;
                } else {
                    tippedStreak = 0;
                }

                // Debounce the shared orientation; one confirmed change is one tip event.
                if (observedUpCell == rawUpCell) {
                    rawUpStreak++;
                } else {
                    rawUpCell = observedUpCell;
                    rawUpStreak = 1;
                }
                if (rawUpStreak >= Math.max(1, Tune.confirmFrames)) {
                    if (observedUpCell != confirmedUpCell) {
                        confirmedUpCell = observedUpCell;
                        tipCount++;
                        tippedLatched = true;
                    }
                }
            }

            tagAimPose = toFieldAim(best);
            if (bestScorable != null) {
                scorableFrame = true;
                scorableAimPose = toFieldAim(bestScorable);
                scorableTimer.reset();
            }
        } catch (Exception e) {
            status = "detection error: " + e.getMessage();
        }
    }

    /**
     * Hive Tags scorable rule: roll within the limit, and (clusters) name starts with the
     * alliance letter R/B. Singles without a usable name fall back to the alliance tag families.
     */
    /**
     * Cell identity for tip tracking: 0 = Audience cell, 1 = Scoring cell, -1 = unknown
     * (cluster metadata without member ids), -2 = identifiable as the other alliance's tags.
     * Member ids come from the real SDK's protected getMemberIds() (reflection) or the
     * simulator's public method.
     */
    private int identifyCell(AprilTagDetection d) {
        int[] ids = null;
        if (d instanceof AprilTagSingleDetection) {
            ids = new int[]{((AprilTagSingleDetection) d).id};
        } else if (d instanceof AprilTagClusterDetection) {
            AprilTagClusterMetadata meta = ((AprilTagClusterDetection) d).metadata;
            if (meta != null) {
                try {
                    Method m = meta.getClass().getMethod("getMemberIds");
                    Object r = m.invoke(meta);
                    ids = toIds(r);
                } catch (Exception e) {
                    try {
                        Method m = AprilTagClusterMetadata.class.getDeclaredMethod("getMemberIds");
                        m.setAccessible(true);
                        Object r = m.invoke(meta);
                        ids = toIds(r);
                    } catch (Exception ignored) {
                    }
                }
            }
        }
        if (ids == null || ids.length == 0) return -1;
        if (runtime == null || runtime.GlobalAlliance == null) return -1;

        boolean otherAllianceHiveId = false;
        for (int id : ids) {
            if (id < Tune.minHiveTagId || id > Tune.maxHiveTagId) continue;
            if (contains(Context.TagFamilies.get(runtime.GlobalAlliance, "Audience"), id)) return 0;
            if (contains(Context.TagFamilies.get(runtime.GlobalAlliance, "Scoring"), id)) return 1;
            otherAllianceHiveId = true;
        }
        return otherAllianceHiveId ? -2 : -1;
    }

    private static int[] toIds(Object list) {
        if (!(list instanceof List)) return null;
        List<?> l = (List<?>) list;
        int[] out = new int[l.size()];
        for (int i = 0; i < out.length; i++) {
            Object o = l.get(i);
            if (!(o instanceof Number)) return null;
            out[i] = ((Number) o).intValue();
        }
        return out;
    }

    private static boolean contains(int[] arr, int v) {
        if (arr == null) return false;
        for (int x : arr) if (x == v) return true;
        return false;
    }

    private boolean isScorable(AprilTagDetection d) {
        if (d.ftcPose == null) return false;
        if (Math.abs(d.ftcPose.roll) > Tune.maxScorableRollDeg) return false;
        if (!Tune.allianceScorable || runtime == null || runtime.GlobalAlliance == null) return true;

        String name = "";
        try {
            if (d instanceof AprilTagSingleDetection && ((AprilTagSingleDetection) d).metadata != null) {
                name = String.valueOf(((AprilTagSingleDetection) d).metadata.name);
            } else if (d instanceof AprilTagClusterDetection && ((AprilTagClusterDetection) d).metadata != null) {
                name = String.valueOf(((AprilTagClusterDetection) d).metadata.name);
            }
        } catch (Exception ignored) {
        }
        name = name.trim();
        if (!name.isEmpty()) {
            char c = Character.toUpperCase(name.charAt(0));
            return runtime.GlobalAlliance == Context.Alliance.RED ? c == 'R' : c == 'B';
        }
        if (d instanceof AprilTagSingleDetection) {
            int id = ((AprilTagSingleDetection) d).id;
            for (String loc : new String[]{"Audience", "Scoring"}) {
                for (int gid : Context.TagFamilies.get(runtime.GlobalAlliance, loc)) {
                    if (gid == id) return true;
                }
            }
            return false;
        }
        return true; // cluster with no name metadata: roll rule already passed
    }

    /** Sets the upright pitch baseline from the nearest cell right now (VisionTest Y). False when nothing is seen. */
    public boolean calibrateBaseline() {
        if (Double.isNaN(bestPitch)) return false;
        Tune.baselinePitchDeg = bestPitch;
        Tune.baselineLockedByUser = true;
        baselineLockedThisRun = true;
        // Re-read every cell against the manual baseline (Hive Tags absolute semantics).
        for (int i = 0; i < cellBaselineSet.length; i++) cellBaselineSet[i] = false;
        orientationInitialized = false;
        rawUpStreak = 0;
        return true;
    }

    /** Debounced current state: true while the hive is in the odd-tip orientation (Scoring cell up). */
    public boolean isTippedNow() { return orientationInitialized && confirmedUpCell == 1; }

    /** Confirmed tip events this OpMode (each stable-state flip counts once). */
    public int getTipCount() { return tipCount; }

    public boolean isTipStateInitialized() { return orientationInitialized; }

    /** |nearest pitch - that cell's baseline| in degrees, NaN when nothing is seen. */
    public double getPitchDeviationDeg() {
        if (Double.isNaN(bestPitch)) return Double.NaN;
        double baseline = cellBaselineSet[bestCellIndex]
                ? cellBaselinePitch[bestCellIndex] : Tune.baselinePitchDeg;
        return Math.abs(bestPitch - baseline);
    }

    public boolean isScorableFrame() { return scorableFrame; }

    /** Camera-frame tag pose -> field XY aim point using odometry + tuned extrinsics. Experimental: only used in tag-aim mode. */
    private Pose toFieldAim(AprilTagDetection d) {
        Pose robot = robotPose();
        if (robot == null || d.ftcPose == null) return null;

        double h = robot.heading();
        double fx = Math.cos(h), fy = Math.sin(h);          // robot forward (Pedro, CCW+)
        double lx = -Math.sin(h), ly = Math.cos(h);         // robot left
        double camYaw = h - Math.toRadians(Tune.camYawRightDeg); // right turn = clockwise = heading decreases

        double camX = robot.x() + Tune.camForwardIn * fx + Tune.camLeftIn * lx;
        double camY = robot.y() + Tune.camForwardIn * fy + Tune.camLeftIn * ly;

        // ftcPose: x = right, y = forward (camera frame, inches)
        double right = d.ftcPose.x;
        double fwd = d.ftcPose.y;
        double tagX = camX + fwd * Math.cos(camYaw) + right * Math.sin(camYaw);
        double tagY = camY + fwd * Math.sin(camYaw) - right * Math.cos(camYaw);

        return new Pose(tagX, tagY, h);
    }

    private Pose robotPose() {
        if (runtime == null) return null;
        if (runtime.follower != null) return runtime.follower.pose();
        return runtime.pose;
    }

    public boolean isReady() { return ready; }
    public String status() { return status; }

    /** Latched: once confirmed tipped, stays tipped for the rest of the OpMode (a hive does not un-tip itself). */
    public boolean isTippedConfirmed() { return tippedLatched; }
    public boolean isTippedFrame() { return tippedFrame; }
    public int getTippedStreak() { return tippedStreak; }

    /** Tilt of the closest hive tag this frame (deg from vertical), NaN when nothing is seen. */
    public double getLastTiltDeg() { return lastTiltDeg; }
    public double getBestPitch() { return bestPitch; }
    public double getBestRoll() { return bestRoll; }
    public double getBestRange() { return bestRange; }
    public int getVisibleHiveTags() { return visibleHiveTags; }
    /** Tag id of the closest hive tag; -2 for a cluster origin, -1 when nothing is seen. */
    public int getSeenTagId() { return seenTagId; }
    public String getLastClusterName() { return lastClusterName; }

    /**
     * Bearing to the nearest goal-cluster tag, degrees right of the webcam optical axis,
     * consumed once per changed camera frame (null when no goal tag was just seen).
     * For turret correction - see RobotOpMode.applyWebcamCorrection.
     */
    public Double consumeGoalBearingRightDeg() {
        if (!goalFresh || Double.isNaN(goalBearingRightDeg)) return null;
        goalFresh = false;
        return goalBearingRightDeg;
    }

    public double getGoalBearingRightDeg() { return goalBearingRightDeg; }
    public double getGoalRangeIn() { return goalRangeIn; }

    /** Last tag-derived aim point (scorable cell preferred), or null if stale (>1.5 s). */
    public Pose aimPose() {
        if (scorableAimPose != null && scorableTimer.seconds() <= 1.5) return scorableAimPose;
        if (tagAimPose == null || seenTimer.seconds() > 1.5) return null;
        return tagAimPose;
    }

    public void closePortal() {
        try {
            if (portal != null) portal.close();
        } catch (Exception ignored) {
        }
        portal = null;
        processor = null;
        ready = false;
    }
}
