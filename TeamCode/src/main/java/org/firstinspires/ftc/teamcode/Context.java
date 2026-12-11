package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.util.Util.lerp;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.Util;
import org.jetbrains.annotations.Nullable;

import java.lang.reflect.Field;
import java.util.HashMap;
import java.util.List;

import static org.firstinspires.ftc.teamcode.util.Util.compare;
import static org.firstinspires.ftc.teamcode.util.Util.normalize;

/**
 * Asimov Runtime, criando a ponte entre {@code Auto -> TeleOp} e conectando o robô aos seus mecanismos.
 */
public class Context {
    public static Pose autonomousEnd = new Pose(0, 0, 0); // TODO: change this later
    public static double targetBoost = 0;

    /** Do not edit, do not override. */
    public Follower follower;

    /** Tag id -> lateral offset (inches) of that tag from the center of its 4-tag cluster. */
    public static HashMap<Integer, Double> tagMap = new HashMap<>(16);

    public static final double[] CLUSTER_OFFSET_IN = {-6.5, -2.75, 2.75, 6.5};

    public static double clusterOffsetIn(int id) {
        return CLUSTER_OFFSET_IN[Math.floorMod(id - 30, 4)];
    }

    public static void reset() {
        runtime = null;
    }

    public static class Constants {
        public void editSetting(String setting, Object v) {
            try {
                Field f = this.getClass().getField(setting);
                f.setAccessible(true);
                f.set(this, v);
            } catch (NoSuchFieldException | IllegalAccessException e) {
                throw new RuntimeException(e);
            };
        }
    }

    public static final double FIELD_CENTER = 72.0;

    public static class HiveLocations {
        /* instead of fixing the issue I added more values to tune omygod
        *  the commit says the values are "not guessed."
        *  TODO: this is a lie, remember to tune.
        */
        @Config
        public static class HiveTune {
            public static double depthTrimIn = 0;
            public static double scoringTrim = 4;
            public static double xTrimIn = -4;
        }

        public static final double HIVE_SPACING_IN = 25.5;
        public static final double OPENING_OFFSET_IN = 16.0;

        /** Inches past the field midline the robot must cross before the aimed side flips (stops flicker on the line). */
        public static final double SIDE_HYSTERESIS_IN = 4.0;

        /**
         * Which hive the robot should aim at, from where it is on the field.
         * Audience half is y &lt; FIELD_CENTER, Scoring half is y &gt; FIELD_CENTER (same layout as {@link #get}).
         * Keeps {@code current} while the robot is inside the hysteresis band around the midline.
         */
        public static String sideForPose(Pose pose, String current) {
            if (pose == null) return current;

            if (pose.y() < FIELD_CENTER - SIDE_HYSTERESIS_IN) return "Audience";
            if (pose.y() > FIELD_CENTER + SIDE_HYSTERESIS_IN) return "Scoring";

            return current == null ? (pose.y() < FIELD_CENTER ? "Audience" : "Scoring") : current;
        }

        public Context ctx;

        /** The other hive opening: "Audience" <-> "Scoring". Used when the hive is tipped (see HiveCamera). */
        public static String opposite(String location) {
            if (location == null) return null;
            return compare(location, "Audience") ? "Scoring" : "Audience";
        }

        // --- Hive frame obstacle (Manual 9.6.1: frame 49.46 in wide x 38.95 in deep at its base,
        // centred on the field). Robot CENTRES must stay outside this rectangle inflated by a
        // clearance margin, otherwise the chassis/nose kisses the frame when searching under a hive.
        public static final double FRAME_HALF_WIDTH_IN = 49.46 / 2.0;  // x (red hive west, blue east)
        public static final double FRAME_HALF_DEPTH_IN = 38.95 / 2.0;  // y (Audience/Scoring)

        private static double frameLeft(double clearanceIn) { return FIELD_CENTER - FRAME_HALF_WIDTH_IN - clearanceIn; }
        private static double frameRight(double clearanceIn) { return FIELD_CENTER + FRAME_HALF_WIDTH_IN + clearanceIn; }
        private static double frameBottom(double clearanceIn) { return FIELD_CENTER - FRAME_HALF_DEPTH_IN - clearanceIn; }
        private static double frameTop(double clearanceIn) { return FIELD_CENTER + FRAME_HALF_DEPTH_IN + clearanceIn; }

        /** True when a robot centre at (x, y) would be inside the inflated hive-frame footprint. */
        public static boolean insideHiveFrame(double x, double y, double clearanceIn) {
            return x > frameLeft(clearanceIn) && x < frameRight(clearanceIn)
                    && y > frameBottom(clearanceIn) && y < frameTop(clearanceIn);
        }

        /** True when segment (x1,y1)->(x2,y2) passes through the interior of the inflated footprint. */
        public static boolean segmentHitsHiveFrame(double x1, double y1, double x2, double y2, double clearanceIn) {
            double minX = frameLeft(clearanceIn), maxX = frameRight(clearanceIn);
            double minY = frameBottom(clearanceIn), maxY = frameTop(clearanceIn);
            double dx = x2 - x1, dy = y2 - y1;
            double tMin = 0, tMax = 1;

            if (Math.abs(dx) < 1e-9) {
                if (x1 <= minX || x1 >= maxX) return false;
            } else {
                double t1 = (minX - x1) / dx, t2 = (maxX - x1) / dx;
                tMin = Math.max(tMin, Math.min(t1, t2));
                tMax = Math.min(tMax, Math.max(t1, t2));
            }
            if (Math.abs(dy) < 1e-9) {
                if (y1 <= minY || y1 >= maxY) return false;
            } else {
                double t1 = (minY - y1) / dy, t2 = (maxY - y1) / dy;
                tMin = Math.max(tMin, Math.min(t1, t2));
                tMax = Math.min(tMax, Math.max(t1, t2));
            }
            return tMax > tMin && tMax > 0 && tMin < 1;
        }

        /**
         * Pushes (x, y) out of the inflated footprint to the nearest edge, never pushing across
         * the x=72 midline for the given alliance. Returns the input pose unchanged when outside.
         */
        public static Pose clampOutsideHiveFrame(Pose pose, double clearanceIn, Alliance alliance) {
            if (pose == null || !insideHiveFrame(pose.x(), pose.y(), clearanceIn)) return pose;

            double left = frameLeft(clearanceIn), right = frameRight(clearanceIn);
            double bottom = frameBottom(clearanceIn), top = frameTop(clearanceIn);

            double bestX = pose.x(), bestY = pose.y();
            double bestDist = Double.MAX_VALUE;

            // Own-side vertical edge + both horizontal edges are allowed pushes.
            if (alliance != Alliance.BLUE) { // west edge (also when alliance unknown)
                double d = pose.x() - left;
                if (d < bestDist) { bestDist = d; bestX = left; bestY = pose.y(); }
            }
            if (alliance != Alliance.RED) { // east edge
                double d = right - pose.x();
                if (d < bestDist) { bestDist = d; bestX = right; bestY = pose.y(); }
            }
            {
                double d = pose.y() - bottom;
                if (d < bestDist) { bestDist = d; bestX = pose.x(); bestY = bottom; }
            }
            {
                double d = top - pose.y();
                if (d < bestDist) { bestDist = d; bestX = pose.x(); bestY = top; }
            }

            return new Pose(bestX, bestY, pose.heading());
        }

        /**
         * Detour waypoint on the alliance-side face of the inflated footprint for a segment that
         * hits it: the candidate (side corners / face midpoint) minimising travel whose two
         * sub-segments stay clear. Null when no candidate works.
         */
        public static Pose hiveDetourWaypoint(double x1, double y1, double x2, double y2,
                                             double clearanceIn, Alliance alliance) {
            double edgeX = alliance == Alliance.BLUE
                    ? frameRight(clearanceIn) : frameLeft(clearanceIn);
            double bottom = frameBottom(clearanceIn), top = frameTop(clearanceIn);
            double midY = Math.max(bottom, Math.min(top, (y1 + y2) / 2.0));

            double[][] candidates = {
                    {edgeX, bottom},
                    {edgeX, top},
                    {edgeX, midY},
            };

            Pose best = null;
            double bestLen = Double.MAX_VALUE;
            for (double[] c : candidates) {
                double len = Math.hypot(c[0] - x1, c[1] - y1) + Math.hypot(x2 - c[0], y2 - c[1]);
                boolean clear = !segmentHitsHiveFrame(x1, y1, c[0], c[1], clearanceIn)
                        && !segmentHitsHiveFrame(c[0], c[1], x2, y2, clearanceIn);
                if (clear && len < bestLen) {
                    bestLen = len;
                    best = new Pose(c[0], c[1], Math.atan2(y2 - c[1], x2 - c[0]));
                }
            }
            return best;
        }

        public HiveLocations(Context ctx) {
            this.ctx = ctx;
        }

        public Pose get() {
            if (ctx == null) return null;
            return get(ctx.GlobalAlliance, ctx.location);
        }

        public static Pose get(Alliance alliance, String location) {
            if (alliance == null || location == null) return null;

            boolean audience = compare(location, "Audience");
            if (!audience && !compare(location, "Scoring")) return null;

            double side = alliance == Alliance.BLUE ? 1 : -1;
            double x = FIELD_CENTER + (HIVE_SPACING_IN / 2 - HiveTune.xTrimIn) * side;
            if (!audience) {
                x += HiveTune.scoringTrim;
            }
            double depth = OPENING_OFFSET_IN + HiveTune.depthTrimIn;
            double y = FIELD_CENTER + (audience ? -depth : depth);

            return new Pose(x, y);
        }
    }

    public static class ShooterConstants extends Constants {

        public static class BackShooter {
            public double kP = 0.01, kI = 0.001, kD = 0.005, kS = 0.16, kV = 0.0000571;
        }

        public static class Coefficients {
            public double kP = 0.1, kI = 0, kD = 0, kS = 0, kV = 0.05;
        }

        public void editSetting(String setting, Object v) {
            try {
                Field f = this.getClass().getField(setting);
                f.setAccessible(true);
                f.set(this, v);
            } catch (NoSuchFieldException | IllegalAccessException e) {
                throw new RuntimeException(e);
            };
        }

        public static class ShootingUnit {
            public final double ta, multiplier, hoodAngle;
            public ShootingUnit(double targetArea, double mult, double hood) {
                ta = targetArea; multiplier = mult; hoodAngle = hood;
            }

            /** for templates */
            public ShootingUnit() {
                ta = 0; multiplier = 0; hoodAngle = 0;
            }

            public List<Double> asList() {
                return List.of(ta, multiplier, hoodAngle);
            }
        }

        public static class OdometryUnit {
            public final Pose pose;
            public final double multiplier, hoodAngle;

            public OdometryUnit(Pose pos, double m, double hood) {
                pose = pos; multiplier = m; hoodAngle = hood;
            }

            public OdometryUnit() {
                pose = Pose.zero(); multiplier = 0; hoodAngle = 0;
            }
        }

        public ShootingUnit[] table = {
                new ShootingUnit()
        };

        public OdometryUnit[] withOdometry = {
                new OdometryUnit()
        };


        public ShootingUnit getUnit(double ta) {
            @Nullable
            ShootingUnit res = null;
            for (ShootingUnit un : table) {
                if (un.ta == ta) {
                    res = un;
                }
            }

            if (res == null) {
                ShootingUnit[] closest = getClosestUnits(ta);

                double alpha = normalize(ta, closest[0].ta, closest[1].ta);
                double multiplier = lerp(closest[0].multiplier, closest[1].multiplier, alpha);
                double hoodAngle = lerp(closest[0].hoodAngle, closest[1].hoodAngle, alpha);

                res = new ShootingUnit(ta, multiplier, hoodAngle);
            }

            return res;
        }

        public ShootingUnit[] getClosestUnits(double ta) {
            ShootingUnit last = new ShootingUnit();
            ShootingUnit[] res = new ShootingUnit[2];
            for (ShootingUnit un : table) {
                if (ta < un.ta && ta > last.ta) {
                    res[0] = last;
                    res[1] = un;
                }

                last = un;
            }

            if (res[0] == null || res[1] == null) {
                throw new ArithmeticException("Cannot find closest units, please, insert more units inside the Look Up Table");
            }

            return res;
        }

        public OdometryUnit getUnit(Pose pos) {
            @Nullable
            OdometryUnit res = null;
            for (OdometryUnit un : withOdometry) {
                if (un.pose == pos) {
                    res = un;
                }
            }

            if (res == null) {
                OdometryUnit[] closest = getClosestUnits(pos);

                Pose a = closest[0].pose, b = closest[1].pose;

                double dx = b.x() - a.x();
                double dy = b.y() - a.y();

                double d = dx * dx + dy * dy;
                if (d == 0) return closest[0]; // both points are equal, somehow;

                double alpha = ((pos.x() - a.x()) * dx + (pos.y() - a.y()) * dy) / d;
                double multiplier = lerp(closest[0].multiplier, closest[1].multiplier, alpha);
                double hoodAngle = lerp(closest[0].hoodAngle, closest[1].hoodAngle, alpha);

                res = new OdometryUnit(pos, multiplier, hoodAngle);
            }

            return res;
        }

        public OdometryUnit[] getClosestUnits(Pose pos) {
            OdometryUnit last = new OdometryUnit();
            OdometryUnit[] res = new OdometryUnit[2];

            double smallDist = 9999;
            OdometryUnit smallUnit = new OdometryUnit(), altSmallUnit = new OdometryUnit();
            double altSmallDist = 9999;

            for (OdometryUnit un : withOdometry) {
                if (pos.distance(un.pose) < smallDist) {
                    altSmallDist = smallDist;
                    altSmallUnit = smallUnit;

                    smallDist = pos.distance(un.pose);
                    smallUnit = un;
                }
            }

            res[0] = smallUnit; res[1] = altSmallUnit;

            return res;
        }

        /**
         * Gets the unit from both Pose and the Target Area, getting their average
         * and utilizing that as a result. Good for precision giving both tunings.
         * @param pos Current Pose.
         * @param ta Limelight Target Area.
         * @return OdometryUnit with averaged multipler and hoodAngle values.
         */
        public OdometryUnit fromBoth(Pose pos, double ta) {
            ShootingUnit fromTA = getUnit(ta);
            OdometryUnit fromPose = getUnit(pos);

            double mult = (fromTA.multiplier + fromPose.multiplier) / 2;
            double angle = (fromTA.hoodAngle + fromPose.hoodAngle) / 2;

            return new OdometryUnit(pos, mult, angle);
        }
    };

    public static class TurretConstants extends Constants {
        // Custom PIDF (not NextFTC control)
        public double posKp = 0.008, posKi = 0.0005, posKd = 0.004;
        public double posKf = 1.0; // multiplies -botAngularVelocity for disturbance cancellation

        // Inner velocity loop, handed directly to NextMotor built-in velocity controller
        public double velKp = 0.01, velKi = 0.002, velKd = 0.0;
        public double velKs = 0.08, velKv = 0.00242, velKa = 0.0;

        public int MAX_ANGLE = 300;
        public int WRAP_CENTER = 0, WRAP_TOLERANCE = 10;
        public int MOTOR_GEAR = 20, TURRET_GEAR = 40;
        public double GEAR_RATIO;

        public String motorName = "turret";

        // em tese use angleTolerance = 2, mas pode chutar qualquer valor sei lá.
        public double angleTolerance = 7;


        public TurretConstants() {
            GEAR_RATIO = (double) TURRET_GEAR / MOTOR_GEAR;
            fillTagMap();
        }

        public void fillTagMap() {
            tagMap.clear();

            for (int id = 30; id <= 45; id++) {
                tagMap.put(id, clusterOffsetIn(id));
            }
        }

        public void lazyFill() {
            fillTagMap();
        }

        public TurretConstants(double MAX_VELOCITY) {
            GEAR_RATIO = (double) TURRET_GEAR / MOTOR_GEAR;
        }

        public void editSetting(String setting, Object v) {
            try {
                Field f = this.getClass().getField(setting);
                f.setAccessible(true);
                f.set(this, v);
            } catch (NoSuchFieldException | IllegalAccessException e) {
                throw new RuntimeException(e);
            };
        }

        public double compress(double angle) {
            angle = ((angle + 180) % 360 + 360) % 360 - 180;
            return angle / 180;
        }
    };

    public static class IntakeConstants extends Constants {
        public double kP = 15, kF = 0.1;

        public IntakeConstants() {};


    }

    public void editSetting(String setting, Object v) {
        try {
            Field f = this.getClass().getField(setting);
            f.setAccessible(true);
            f.set(this, v);
        } catch (NoSuchFieldException | IllegalAccessException e) {
            throw new RuntimeException(e);
        };
    }

    private static int[] fillArray(int[] tags, int a, int b, int c, int d) {
        return new int[]{a, b, c, d};
    }

    private static int[] fillArray(int... vals) {
        return vals;
    }

    public static class TagFamilies {
        private Alliance alliance;

        public static int[] get(Alliance alliance, String location) {
            int[] tags = new int[4];

            tags = fillArray(0, 0, 0, 0);

            if (location == null) {
                return new int[4];
            }

            if (alliance == Alliance.BLUE) {
                if (compare(location, "Audience")) {
                    tags = fillArray(38, 39, 40, 41);
                } else if (compare(location, "Scoring")) {
                    tags = fillArray(42, 43, 44, 45);
                }
            } else if (alliance == Alliance.RED) {
                if (compare(location, "Audience")) {
                    tags = fillArray(34, 35, 36, 37);
                } else if (compare(location, "Scoring")) {
                    tags = fillArray(30, 31, 32, 33);
                }
            }

            return tags;
        }

        public static int[] get(Context ctx) {
            return Context.TagFamilies.get(ctx.GlobalAlliance, ctx.location);
        }

        public TagFamilies() {

        }

        public TagFamilies(Alliance alliance) {
            this.alliance = alliance;
        }

        public int[] get(String location) {
            return get(alliance, location);
        }
    }

    @Nullable
    public Alliance GlobalAlliance;

    @Nullable
    public String location;

    @Nullable
    public Pose pose;

    public Context switchLocation() {
        if (location == null || compare(location, "Audience")) {
            location = "Scoring";
        } else {
            location = "Audience";
        }

        return this;
    }

    public Context update(@Nullable Alliance alliance, @Nullable String location, @Nullable Pose pose, @Nullable Follower follower) {
        if (alliance != null) GlobalAlliance = alliance;
        if (location != null) this.location = location;
        if (pose != null) this.pose = pose;
        if (follower != null) this.follower = follower;

        return this;
    }

    public enum Alliance {
        BLUE, RED
    };

    /**
     * If {@code ths} is equal to {@code equal} then turn into {@code then} else turn into {@code elseThen}
     * @param ths this
     * @param equal equal to this
     * @param then become this
     * @param elseThen else...
     * @return then or elseThen
     */
    public static Object isEqualTo(Object ths, Object equal, Object then, Object elseThen) {
        if (ths.equals(equal)) {
            return then;
        } else {
            return elseThen;
        }
    }

    public static Object isEqualTo(Object ths, Object equal, Object then) {
        return isEqualTo(ths, equal, then, equal);
    }

    public static Context setRuntime(@androidx.annotation.Nullable Context ctx) {
        Context.runtime = ctx;

        return Context.runtime;
    };

    public static Context fromOwner(Util.Code code, HardwareMap hw) {
        Context.reset();
        Context.runtime = new Context();
        Context.autonomousEnd = Pose.zero();
        Context.runtime.hardwareMap = hw;
        Context.runtime.setOwner(code);

        return Context.runtime;
    }


    /** Runtime of the whole robot, DO NOT CALL VIA INSTANCE REFERENCE. */
    @Nullable
    public static Context runtime;
    // this is bad code, since I can do Context.runtime.runtime.runtime.runtime.runtime;

    public static Context backup;

    public static Util.Code backupOwner = new Util.Code("");

    @Nullable
    public String owner = "";

    public void setOwner(@Nullable Util.Code code) { owner = code.build(); }

    public boolean isOwner(Util.Code code) {
        return isOwner(code.build());
    }

    public boolean isOwner(String code) {
        if (owner == null) return true;
        return compare(owner, code);
    }

    public HardwareMap hardwareMap;
}