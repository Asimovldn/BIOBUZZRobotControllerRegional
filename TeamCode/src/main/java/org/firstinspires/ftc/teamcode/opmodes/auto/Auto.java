package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import static org.firstinspires.ftc.teamcode.util.Util.compare;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Context;
import org.firstinspires.ftc.teamcode.RobotOpMode;
import org.firstinspires.ftc.teamcode.pedro.Drawing;
import org.firstinspires.ftc.teamcode.systems.hardware.Ramp;
import org.firstinspires.ftc.teamcode.systems.hardware.Intake;
import org.firstinspires.ftc.teamcode.systems.hardware.Shooter;
import org.firstinspires.ftc.teamcode.systems.hardware.Turret;
import org.firstinspires.ftc.teamcode.systems.hardware.core.Mechanism;
import org.firstinspires.ftc.teamcode.systems.sotm.SOTM;
import org.firstinspires.ftc.teamcode.systems.sotm.ShotData;
import org.firstinspires.ftc.teamcode.systems.sotm.ShotSolver;
import org.firstinspires.ftc.teamcode.systems.vision.GroundPollenFinder;
import org.firstinspires.ftc.teamcode.systems.vision.HiveCamera;
import org.firstinspires.ftc.teamcode.util.LazyDrive;
import org.firstinspires.ftc.teamcode.util.Util;
import org.jetbrains.annotations.Nullable;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicLong;
import java.util.function.BooleanSupplier;

/**
 * Base class for autonomous routines. Not registered as an OpMode, subclasses carry {@code @Autonomous}.
 * Alliance comes from {@link #allianceForOpMode()}, poses are written for RED and mirrored for BLUE.
 */
public abstract class Auto extends RobotOpMode {

    @Config
    public static class AutoTune {
        public static double readyTimeoutMs = 1000;
        public static double flowerRampMs = 80;
        public static double feedMs = 900;
        public static double shootMs = 2100;
        public static double delayShootMs = 85;
        public static double pathTimeoutMs = 2500;
        public static double flowerTimeoutMs = 600;
        public static double longPathTimeoutMs = 3500;
        public static double pathToleranceIn = 1.5;
        public static double handoffToleranceIn = 6;
        public static double pathToleranceDeg = 10;
        public static double finalExtraFeedMs = 800;
        public static double gardenDwellMs = 200;
        /** Pollen taken per flower/garden pickup (Manual 10.3 staging: 4 per flower/garden). */
        public static int flowerPickupBalls = 4;
        public static int gardenPickupBalls = 4;
        public static double turretReadyDeg = 1.0;
        /** Once a volley's feeder has started, it only pauses when aim error exceeds this (deg): avoids relay chatter on turret jitter. */
        public static double feedAimReleaseDeg = 12.0;
        public static boolean earlyFinish = true;
        public static boolean holdAfterPath = true;
        public static boolean keepSpinning = true;
        public static boolean learnBias = true;
        public static double autoSeconds = 30;
        public static double parkReserveSec = 2.5;
        public static double flowerMinSec = 10;
        public static double spinDownTimeoutMs = 800;
        public static boolean shotDetect = true;
        public static int balls = 4;
        public static double minFeedMs = 500;
        public static double shotSettleMs = 80;
        public static double dryFeedMs = 800;
        public static double turretReachMarginDeg = 6;
        public static double turretComfortDeg = 100;
        public static double faceToleranceDeg = 6;
        public static double faceTimeoutMs = 600;
        // --- Ground Limelight (Hive Vision) pollen chase ---
        public static boolean pollenChaseEnabled = true;
        /** Stage only starts with at least this many seconds left (gated() also parks it at parkReserveSec). */
        public static double pollenMinSecLeft = 7;
        public static double pollenChaseTimeoutMs = 2000;
        /** Give up at one search stop when no pollen has been seen for this long (and we are not mid-drive). */
        public static double pollenNoSeeGiveUpMs = 800;
        /** Chase timeout for post-shot pollen collection at hive ends (drive + scan + intake). */
        public static double pollenCollectionTimeoutMs = 8000;
        /** Balls to collect per chase stage before stopping on its own (also capped by possession, below). */
        public static int pollenMaxTargets = 10;
        /**
         * Stop this far short of the ball centre so the intake mouth reaches it, inches.
         * Approx (centre-to-intake-mouth distance) - ball radius: mouth must actually reach
         * the ball. Was 11in (stopped short of the mouth, balls never entered); lens now sits
         * behind centre (forwardOffset -1), so no overshoot concern. Tune by measuring mouth.
         * For floor intake: intake mouth is ~14in ahead of robot center (robotRadius+1).
         * Robot must stop ~14in short of ball center so intake mouth reaches ball.
         * The dwell "same ball" check uses a 15in radius to account for robot driving to the ball.
         */
        public static double pollenStopShortIn = 14;
        /** Stationary intake dwell at each ball stop before judging pickup success, ms. */
        public static double intakeDwellMs = 1500;
        /**
         * Slowed final approach: drive to a pre-stop this far short of the chase stop, then a
         * short final Pedro segment from rest. Foresight braking over a short segment caps peak
         * speed, so the robot creeps into the ball instead of ramming it (or the wall behind it).
         */
        public static boolean slowApproachEnabled = true;
        public static double slowApproachIn = 12;
        /**
         * Minimum drive distance (inches) before switching to dwell-at-ball.
         * Was 2in: with pollenStopShortIn=14 and collection spot at ~11.5in from ball,
         * robot stops 1.5in short and dwells instead of driving the last critical inches.
         * Reduce to 0.3in to ensure robot reaches the intake-optimal position.
         */
        public static double minDriveToBallIn = 0.3;
        /**
         * Spin-scan at each search stop: rotate in steps and chase anything that appears,
         * instead of only looking where the robot happens to face on arrival. Repeats after
         * each pickup (demo-style continuous re-acquire) until the stop budget/timeout.
         */
        public static boolean scanEnabled = true;
        public static int scanSteps = 8;
        public static double scanStepToleranceDeg = 15;
        public static int scanSettleFrames = 1;
        public static double scanTimeoutMs = 5000;
        /** If this hive area has no (more) pollen to fill up, drive to the other hive and search there. */
        public static boolean pollenRelocateEnabled = true;
        /** Search pose = other opening offset this far toward our alliance wall, inches. */
        public static double hiveSearchBackOffIn = 28;
        /** Search pose = other opening offset this far outward from field centre (y), inches. */
        public static double hiveSearchOutwardIn = 12;
        /** Shooting/search spots sit this far from the hive frame base (spots pulled toward the walls). */
        public static double shootingSpotDistanceIn = 22;
        /**
         * Hive-frame obstacle clearance (Manual 9.6.1 frame base 49.46 x 38.95 in at field centre):
         * robot CENTRES stay at least this far outside the frame footprint on every dynamic drive
         * (chase, hive relocation, park), detouring around the alliance-side face when needed.
         */
        public static double hiveClearanceIn = 12;
        /**
         * Robot-centre target clamp inside the walls: stops never aim closer than this to a wall.
         * Must exceed the robot's furthest extent from centre (nose + ramp) or the nose touches
         * the wall before the centre can reach the stop and the follower rams it indefinitely.
         */
        public static double fieldWallMarginIn = 18;
        // --- BIOBUZZ G407: never CONTROL more than 4 scoring elements ---
        public static int maxPossession = 4;
        /** Pre-loads contacting the robot at start (Manual G304.G: exactly 4). Software estimate only: no ball sensor in code. */
        public static int startingBalls = 4;
        /** Extra balls assumed already carried on top of the estimate (raise if pickups happen off-stage). */
        public static int pollenAssumeCarrying = 0;
        // --- Webcam hive-tipped extra volley ---
        public static boolean tippedAimEnabled = true;
        /** Extra balls fired at the tipped hive (only when the webcam confirms tipped). */
        public static int tippedExtraBalls = 4;
        public static double tippedFeedMs = 2800;
        /** 0 = shoot at the opposite opening, 1 = shoot at the tag-derived aim point (experimental). */
        public static int tippedAimMode = 0;
        // --- Endgame: at endgameTriggerSec left, shoot what is left, then park (LOADING ZONE) ---
        public static boolean endgameEnabled = true;
        public static double endgameTriggerSec = 3.0;
        /** Hard cap on the whole endgame shot (spin-up wait + feed), ms, so parking still fits. */
        public static double endgameShootBudgetMs = 1700;
        public static double endgameFeedMs = 1500;
        public static double endgameParkToleranceIn = 4;
        // --- Tip loop: sweep for pollen, shoot blocks at the upward cell, repeat for more tips ---
        public static boolean tipLoopEnabled = true;
        /** Loop stage only starts with at least this many seconds left. */
        public static double tipLoopMinSecLeft = 6;
        /** Loop is cut at this many seconds left (dynamic park + 3s endgame watcher take over after). */
        public static double tipLoopCutSec = 4.0;
        /** Full cycle repetitions (both hive ends per cycle; each end shoots its own block). */
        public static int tipLoopMaxBlocks = 5;
        /** Intake dwell at cycle start to pull tile preloads into the shooter before shooting, ms. */
        public static double preloadDwellMs = 800;
        /** Minimum carried balls to shoot a block (Manual: enough in the upward cell tips the hive). */
        public static int tipMinBlockBalls = 2;
        public static double tipBlockFeedMs = 2400;
        /** Dry-feed wait inside a block shot: ends the feed this long after the last ball left. 500ms ended blocks mid-queue (2 of 4 balls fired). */
        public static double tipBlockDryMs = 1200;
        /** Let a tipped hive settle (spilled elements hit the floor, G409) before sweeping again, ms. */
        public static double tipSettleMs = 700;
        /** Third sweep stop (after both hive areas): the garden pose, where 4 pollen are staged. */
        public static boolean pollenSearchGarden = true;
        /** Aim by webcam tip parity during the loop (initial cell flipped once per confirmed tip). */
        public static boolean tipLoopAimEnabled = true;
    }

    protected Operator paths;
    protected final SOTM sotm = new SOTM();
    protected Context.HiveLocations locs;
    protected ShotSolver.Solution shot;
    protected boolean autoSpin = false;
    protected boolean flowerStageDone = false;
    /** Only true during the tipped-hive extra volley; flips the aim goal (see {@link #aim()}). */
    protected boolean tippedAimActive = false;
    /**
     * Software possession estimate (G407 max 4): starts at the 4 pre-loads, minus balls the
     * shooter RPM-dip counter saw leave, plus pollens the chase arrived at. There is no ball
     * sensor in this code, so treat it as a conservative budget, not a measurement.
     */
    protected int estimatedBalls = 0;
    /** Upward-facing cell at match start (RedSoloA/B first volleys aim here; see locationForOpMode). */
    protected String initialUpCell = "Audience";
    /** Only true inside a tip-loop block shot; aim follows webcam tip parity (see aim()). */
    protected boolean tipLoopAimActive = false;
    protected double turretCmd;

    private double faceHeading = Double.NaN;

    private Command plan;
    private final ElapsedTime matchTimer = new ElapsedTime();
    private int reportTick = 0;

    /** Reduces the Auto to a single Code, for Runtime Owner Operations. */
    public String code() {
        return "BASECLASS";
    }

    /**
     * Starting location follows the POSE frame, not the cluster alliance: Blue comp
     * OpModes run Red poses (poseAlliance RED) with blue clusters, so their frame-relative
     * start location is the same as Red's. No pose mirroring/reset for cluster changes.
     */
    @Override
    public String locationForOpMode() {
        return poseAlliance() == Context.Alliance.BLUE ? "Scoring" : "Audience";
    }

    @Nullable
    public Command routine() {
        return null;
    }

    @Override
    public void init() {
        runtime = Context.fromOwner(new Util.Code("AUTO", allianceForOpMode().toString(), code()), hardwareMap);
        runtime.hardwareMap = hardwareMap;
        runtime.location = locationForOpMode();

        setAlliance(allianceForOpMode());

        intake = new Intake();
        shooter = new Shooter();
        turret = new Turret(runtime);
        ramp = new Ramp();
        hiveCamera = new HiveCamera();
        pollenFinder = new GroundPollenFinder();

        drivetrain = new LazyDrive();

        follower = getFollower();

        for (Mechanism mech : getMechanisms()) {
            mech.passInRuntime(runtime);
            mech.setup();
        }

        paths = new Operator();
        if (poseAlliance() == Context.Alliance.BLUE) paths.mirrorPose(runtime);
        paths.build();

        follower.setPose(paths.startPose());
        runtime.pose = paths.startPose();

        locs = new Context.HiveLocations(runtime);
        estimatedBalls = Math.max(0, Math.min(AutoTune.maxPossession, AutoTune.startingBalls));
        initialUpCell = locationForOpMode();
        ShotData.load(sotm.table);

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        Drawing.init();

        create();
        plan = routine();
    }

    @Override
    public void init_loop() {
        follower.update();

        Pose pose = follower.pose();
        Pose expected = paths.startPose();

        telemetry.addData("Alliance", getAlliance());
        telemetry.addData("Routine", code());
        telemetry.addData("Pose", "%.1f, %.1f, %.0f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Expected", "%.1f, %.1f, %.0f deg", expected.x(), expected.y(), Math.toDegrees(expected.heading()));
        telemetry.addData("Pose error (in)", Math.hypot(pose.x() - expected.x(), pose.y() - expected.y()));
        telemetry.addData("Paths", Operator.count());
        telemetry.addData("Shot table", sotm.table.size() + " rows");
        telemetry.addData("Routine built", plan != null);
        telemetry.addData("Webcam hive", hiveCamera == null ? "null" : hiveCamera.status());
        telemetry.addData("Ground LL", pollenFinder == null ? "null" : pollenFinder.status());
        // Running gate values (dashboard-saved AutoTune overrides source defaults - if the
        // tip loop does nothing, check these first: enabled/minSecLeft/startBalls).
        telemetry.addData("TipLoop gate", "enabled=" + AutoTune.tipLoopEnabled
                + " chase=" + AutoTune.pollenChaseEnabled
                + " minSec=" + AutoTune.tipLoopMinSecLeft
                + " cutSec=" + AutoTune.tipLoopCutSec
                + " startBalls=" + AutoTune.startingBalls
                + " est=" + estimatedBalls);
        telemetry.update();
    }

    @Override
    public void start() {
        Scheduler.reset();
        matchTimer.reset();

        setup();

        getTurret().setMode(Turret.Mode.TRACK);

        if (plan != null) {
            // Endgame safety net: the watcher runs next to the plan. At endgameTriggerSec it
            // fires, which cuts the plan (onlyIf) and runs shoot-remaining + park instead.
            // A plan that finishes early is untouched until the trigger, then just dumps leftovers.
            endgameFired.set(false);
            if (AutoTune.endgameEnabled) {
                Scheduler.schedule(onlyIf(() -> !endgameFired.get(), plan));
                Scheduler.schedule(endgameTrigger());
            } else {
                Scheduler.schedule(plan);
            }
        }

        follower.update();
    }

    @Override
    public void loop() {
        follower.update();

        updateSide();
        aim();
        periodic();

        Scheduler.execute();
        updateMechanisms();

        runtime.update(getAlliance(), null, follower.pose(), follower);

        report();
    }

    @Override
    public void stop() {
        Scheduler.reset();
        closeVision();

        if (shooter != null) shooter.brakeNow();
        if (intake != null) intake.setThrottle(0);

        if (follower != null) {
            Pose end = follower.pose();
            Context.autonomousEnd = end;
            if (runtime != null) runtime.pose = end;
        }

        if (runtime != null) runtime.follower = null;
    }

    /** Points turret and ramp at the current goal and, when {@code autoSpin} is on, sets the flywheel speed. */
    protected void aim() {
        Pose goal = Context.HiveLocations.get(poseAlliance(), runtime.location);
        String goalLocation = runtime.location;

        // During the tipped-hive extra volley only: aim where the tipped hive actually is.
        // Normal volleys are never affected, so a false latch cannot flip a regular shot.
        if (goal != null && tippedAimActive && AutoTune.tippedAimEnabled
                && hiveCamera != null && hiveCamera.isTippedConfirmed()) {
            if (AutoTune.tippedAimMode == 1) {
                Pose tagGoal = hiveCamera.aimPose();
                // Tag-derived aim is experimental: only trust it on our own side of the
                // vertical midline (x = 72); otherwise fall through to the flipped opening.
                if (tagGoal != null && pollenFinder != null
                        && !pollenFinder.isOnAllianceSide(tagGoal.x(), follower.pose())) {
                    tagGoal = null;
                }
                if (tagGoal != null) goal = tagGoal;
                else {
                    goalLocation = Context.HiveLocations.opposite(runtime.location);
                    Pose flipped = Context.HiveLocations.get(poseAlliance(), goalLocation);
                    if (flipped != null) goal = flipped;
                }
            } else {
                goalLocation = Context.HiveLocations.opposite(runtime.location);
                Pose flipped = Context.HiveLocations.get(runtime.GlobalAlliance, goalLocation);
                if (flipped != null) goal = flipped;
            }
        }

        // During a tip-loop block shot: aim at the currently upward-facing cell. The webcam
        // counts confirmed tips all match; each tip swaps which cell points up.
        if (goal != null && tipLoopAimActive && AutoTune.tipLoopAimEnabled
                && hiveCamera != null && hiveCamera.isReady()) {
            String upCell = hiveCamera.getTipCount() % 2 == 0
                    ? initialUpCell : Context.HiveLocations.opposite(initialUpCell);
            Pose upGoal = Context.HiveLocations.get(poseAlliance(), upCell);
            if (upGoal != null) {
                goal = upGoal;
                goalLocation = upCell;
            }
        }

        if (goal == null) {
            shot = null;
            return;
        }

        Pose pose = follower.pose();
        sotm.update(pose, follower.velocity());

        // turret.setRangeHit(Math.hypot(goal.x() - pose.x(), goal.y() - pose.y()));

        Double vision = turret.consumeVisionAngle();
        Double camVision = webcamVisionAngleAbs();
        if (vision == null) vision = camVision; // single-LL: webcam replaces Limelight fiducial bias feed
        if (vision != null && AutoTune.learnBias) sotm.learnBias(vision, pose, goal, goalLocation);

        ShotSolver.Solution solution = sotm.solve(pose, goal, goalLocation);
        shot = solution.valid ? solution : null;
        if (shot == null) {
            System.out.printf("[DBG aim] t=%.2f NO SOLUTION dist=%.1f loc=%s%n", 
                matchTimer.seconds(), pose.distance(goal), goalLocation);
            return;
        }

        turretCmd = sotm.turretAngleDeg(shot);
        turretCmd = applyWebcamCorrection(turretCmd, camVision);
        turret.setTrackAngle(turretCmd);

        System.out.printf("[DBG aim] t=%.2f dist=%.1f vel=%.0f tof=%.2f valid=%s%n",
                matchTimer.seconds(), shot.distance, shot.velocity, shot.tof, shot.valid);

        if (autoSpin) shooter.spinTo(shot.velocity);
    }

    protected double secondsLeft() {
        return AutoTune.autoSeconds - matchTimer.seconds();
    }

    /** Runs {@code c} only while {@code cond} holds, it is cut as soon as the condition turns false. */
    protected Command onlyIf(BooleanSupplier cond, Command c) {
        return race(c, waitUntil(() -> !cond.getAsBoolean()));
    }

    /**
     * Runs {@code stage} only if at least {@code minSecLeft} seconds are left when it starts, and cuts it
     * when the park reserve is reached. {@code whenDone} runs only if the stage finished by itself.
     */
    protected Command gated(double minSecLeft, Command stage, Runnable whenDone) {
        return gated(minSecLeft, AutoTune.parkReserveSec, stage, whenDone);
    }

    /** As {@link #gated(double, Command, Runnable)} but cut at {@code cutSecLeft} instead of the park reserve. */
    protected Command gated(double minSecLeft, double cutSecLeft, Command stage, Runnable whenDone) {
        final AtomicBoolean go = new AtomicBoolean();

        return sequential(
                instant(() -> go.set(secondsLeft() >= minSecLeft)),
                race(
                        sequential(stage, instant(whenDone)),
                        waitUntil(() -> !go.get() || secondsLeft() < cutSecLeft)
                )
        );
    }

    private boolean aimReachable() {
        return shot == null || turret.canReach(turretCmd, AutoTune.turretReachMarginDeg);
    }

    private void turnForShot() {
        faceHeading = Double.NaN;
        if (shot == null || aimReachable()) return;

        Pose pose = follower.pose();
        double comfort = Math.toRadians(AutoTune.turretComfortDeg);
        double a = Util.wrapRad(shot.fieldAngle + comfort);
        double b = Util.wrapRad(shot.fieldAngle - comfort);

        faceHeading = Math.abs(Util.wrapRad(a - pose.heading())) <= Math.abs(Util.wrapRad(b - pose.heading())) ? a : b;
        follower.hold(new Pose(pose.x(), pose.y(), faceHeading));
    }

    private boolean facingForShot() {
        if (Double.isNaN(faceHeading)) return true;

        double err = Math.abs(Util.wrapRad(follower.pose().heading() - faceHeading));
        return err < Math.toRadians(AutoTune.faceToleranceDeg);
    }

    /** Rotates in place only when the goal is inside the turret's dead zone, so the volley is not fired off target. */
    protected Command faceShot() {
        return sequential(
                instant(this::turnForShot),
                race(waitUntil(this::facingForShot), waitMs(AutoTune.faceTimeoutMs))
        );
    }

    protected boolean readyToShoot() {
        return aimed() && shooter.isReady();
    }

    protected boolean canFeedNow() {
        // Do not run the feeder dry: with the possession estimate at zero there is nothing to launch.
        return estimatedBalls > 0 && aimed() && shooter.canFeed();
    }

    /** Release condition for a volley already feeding: same checks, much wider aim tolerance. */
    protected boolean canKeepFeeding() {
        return shot != null
                && turret.getMode() == Turret.Mode.TRACK
                && turret.isOnTarget(AutoTune.feedAimReleaseDeg)
                && shooter.canFeed();
    }

    /** Override in subclasses (e.g., TestSoloC) to disable spin-scan for specific pollen chases. */
    protected boolean isScanEnabledForChase() {
        return AutoTune.scanEnabled;
    }

    private boolean aimed() {
        return shot != null
                && turret.getMode() == Turret.Mode.TRACK
                && turret.isOnTarget(AutoTune.turretReadyDeg);
    }

    protected Command spin(boolean on) {
        return instant(() -> {
            autoSpin = on;
            if (!on) shooter.brakeNow();
        });
    }

    protected Command manual(double f, double s, double t) {
        return instant(() -> follower.manual(f, s, t));
    }

    protected Command parkRoutine() {
        return sequential(
                followPath("ParkPose")
        );
    }

    protected Command parkFromScoringRoutine() {
        return sequential(
                followPath("ParkFromScoring")
        );
    }

    /** Ramp off, flywheel off. Never ramp.maxUp(): it overextends the flower servo into the shooter (team instruction). */
    protected Command finishRoutine() {
        return sequential(
                instant(() -> ramp.set(ramp.off())),
                stopSpin(),
                race(waitUntil(() -> shooter.atSpeed(0, 40)), waitMs(AutoTune.spinDownTimeoutMs)),
                instant(() -> ramp.set(ramp.off()))
        );
    }

    /** Audience starts from the start pose. Scoring assumes the robot is already pressed against the scoring flower. */
    protected Command flowerRoutine(String where) {
        if (compare(where, "Audience")) {
            return sequential(
                    instant(() -> ramp.set(ramp.off())),
                    setIntake(0),
                    followPath("preFlowerAudience"),
                    instant(() -> ramp.set(ramp.on())),
                    followPath("flowerAudience", AutoTune.flowerTimeoutMs),
                    setIntake(1),
                    waitMs(AutoTune.feedMs * 0.8),
                    instant(() -> estimatedBalls = Math.min(AutoTune.maxPossession,
                            estimatedBalls + AutoTune.flowerPickupBalls)),
                    setIntake(0.5),
                    instant(() -> ramp.set(ramp.off()))
            );
        }

        return sequential(
                instant(() -> ramp.set(ramp.off())),
                waitMs(40),
                followPath("preFlowerScoring", AutoTune.flowerTimeoutMs),
                instant(() -> ramp.set(ramp.on())),
                waitMs(AutoTune.flowerRampMs / 3),
                setIntake(1),
                followPath("flowerScoring", AutoTune.flowerTimeoutMs),
                waitMs(AutoTune.feedMs * 0.7),
                instant(() -> estimatedBalls = Math.min(AutoTune.maxPossession,
                        estimatedBalls + AutoTune.flowerPickupBalls)),
                setIntake(0.5),
                instant(() -> ramp.set(ramp.off()))
        );
    }

    protected Command scoringRoutineWithFlower() {
        return sequential(
                setIntake(0.5),
                followPath("backupScoring", AutoTune.flowerTimeoutMs),
                waitMs(AutoTune.flowerRampMs),
                setIntake(1),
                followPath("flowerScoring", AutoTune.flowerTimeoutMs, AutoTune.handoffToleranceIn)
        );
    }

    protected Command gardenRoutine() {
        return sequential(
                instant(() -> ramp.set(ramp.off())),
                followPath("preGarden"),
                setIntake(1),
                instant(() -> ramp.set(ramp.off())),
                followPath("toGarden"),
                waitMs(AutoTune.gardenDwellMs * 0.8),
                instant(() -> ramp.set(ramp.on())),
                followPath("backupGarden"),
                setIntake(1),
                instant(() -> ramp.set(ramp.off())),
                followPath("toGarden"),
                instant(() -> estimatedBalls = Math.min(AutoTune.maxPossession,
                        estimatedBalls + AutoTune.gardenPickupBalls))
        );
    }

    /** Spare possession capacity right now, never negative. */
    protected int possessionHeadroom() {
        return Math.max(0, AutoTune.maxPossession - estimatedBalls - AutoTune.pollenAssumeCarrying);
    }

    /** Clamps a robot-centre target inside the field walls (never aim a stop into a wall). */
    protected Pose insideField(Pose target) {
        if (target == null) return null;
        double m = AutoTune.fieldWallMarginIn;
        double maxCoord = 2 * Context.FIELD_CENTER - m;
        double x = Math.max(m, Math.min(maxCoord, target.x()));
        double y = Math.max(m, Math.min(maxCoord, target.y()));
        return new Pose(x, y, target.heading());
    }

    /** Clamps a drive target out of the inflated hive-frame obstacle (see Context.HiveLocations). */
    protected Pose outsideHive(Pose target) {
        return Context.HiveLocations.clampOutsideHiveFrame(
                target, AutoTune.hiveClearanceIn, poseAlliance());
    }

    /**
     * Dynamic path from {@code cur} to {@code target} that never cuts through the inflated
     * hive-frame obstacle: the target is clamped outside the footprint first, and when the
     * straight segment would still clip it, the path detours via the alliance-side face.
     */
    /**
     * Pre-stop for a slowed approach: {@code dest} backed off along the approach direction by
     * {@code slowApproachIn}. Stage 1 drives here (normal speed, obstacle-clamped via
     * {@link #pathTo}); stage 2 is a short final segment from rest, whose Foresight braking
     * profile limits peak speed — the robot creeps the last inches instead of ramming the
     * ball, the hive frame, or the wall behind it.
     */
    protected Pose preStopFor(Pose cur, Pose dest) {
        double dx = dest.x() - cur.x(), dy = dest.y() - cur.y();
        double d = Math.hypot(dx, dy);
        if (d < 1e-6) return dest;
        double back = Math.min(AutoTune.slowApproachIn, d);
        return new Pose(dest.x() - dx / d * back, dest.y() - dy / d * back, dest.heading());
    }

    protected Path pathTo(Pose cur, Pose target) {
        return pathToInternal(cur, target, true);
    }

    /** Variant that allows driving to the hive frame boundary (for pollen collection). */
    protected Path pathToNoHiveClamp(Pose cur, Pose target) {
        return pathToInternal(cur, target, false);
    }

    private Path pathToInternal(Pose cur, Pose target, boolean applyHiveClamp) {
        Pose dest = applyHiveClamp ? insideField(outsideHive(target)) : insideField(target);
        if (!Context.HiveLocations.segmentHitsHiveFrame(
                cur.x(), cur.y(), dest.x(), dest.y(), AutoTune.hiveClearanceIn)) {
            return line(cur, dest).tangent();
        }
        Pose via = Context.HiveLocations.hiveDetourWaypoint(
                cur.x(), cur.y(), dest.x(), dest.y(),
                AutoTune.hiveClearanceIn, poseAlliance());
        if (via == null) return line(cur, dest).tangent();
        return curve(cur, via, dest).tangent();
    }

    /**
     * Ground-Limelight pollen chase at the current spot: intake on, repeatedly drive to the
     * nearest pollen the Hive Vision finder currently sees (re-planned whenever the follower
     * is free), stopping {@code pollenStopShortIn} short of the ball centre and facing it.
     * Ends on timeout, when the possession budget (max 4 - estimate) is filled, or when
     * nothing has been seen for {@code pollenNoSeeGiveUpMs}. The budget is computed when the
     * stage starts, so a chase can never take the robot over 4 by its own pickups.
     * A no-op when the finder is disabled/missing.
     */
    protected Command chasePollens() {
        return chasePollens(new AtomicInteger(), new AtomicBoolean());
    }

    // Custom timeout for chasePollens (0 = use default AutoTune values)
    private double customChaseTimeoutMs = 0;

    protected Command chasePollens(AtomicInteger arrivalsOut, AtomicBoolean seenOut) {
        return chasePollensInternal(arrivalsOut, seenOut, 0);
    }

    protected Command chasePollensWithTimeout(AtomicInteger arrivalsOut, AtomicBoolean seenOut, double timeoutMs) {
        return chasePollensInternal(arrivalsOut, seenOut, timeoutMs);
    }

    private Command chasePollensInternal(AtomicInteger arrivalsOut, AtomicBoolean seenOut, double timeoutMs) {
        final AtomicLong startNs = new AtomicLong();
        final AtomicLong lastSeenNs = new AtomicLong();
        customChaseTimeoutMs = timeoutMs;
        final AtomicInteger arrivals = new AtomicInteger();
        final AtomicInteger budget = new AtomicInteger();
        final AtomicBoolean following = new AtomicBoolean();
        final AtomicBoolean finalApproach = new AtomicBoolean();
        final AtomicBoolean dwelling = new AtomicBoolean();
        final AtomicLong dwellStartNs = new AtomicLong();
        final java.util.concurrent.atomic.AtomicReference<Pose> dwellTarget =
                new java.util.concurrent.atomic.AtomicReference<>();
        final AtomicBoolean verifying = new AtomicBoolean();
        final AtomicLong verifyStartNs = new AtomicLong();
        final AtomicBoolean blocked = new AtomicBoolean();
        // Allow subclasses to disable scanning for specific chases
        final boolean enableScanning = isScanEnabledForChase();
        final AtomicInteger stillCount = new AtomicInteger();
        final java.util.concurrent.atomic.AtomicReference<Pose> targetBall =
                new java.util.concurrent.atomic.AtomicReference<>();
        // Balls that survived a final approach at this stop (missed by the intake or
        // unreachable past the obstacle edge): skip them instead of ending the whole
        // stop after one ball - clustered balls project within a few inches of each
        // other, so a naive still-there check misreads the NEXT ball as the missed one.
        final java.util.ArrayList<Pose> ignoredBalls = new java.util.ArrayList<>();
        // Spin-scan state (see AutoTune.scanEnabled).
        final AtomicBoolean scanning = new AtomicBoolean();
        final AtomicBoolean scanRestarted = new AtomicBoolean();
        final AtomicInteger scanStep = new AtomicInteger();
        final AtomicInteger settledFrames = new AtomicInteger();
        final AtomicLong scanStartNs = new AtomicLong();
        final java.util.concurrent.atomic.AtomicReference<Double> scanTargetHeading =
                new java.util.concurrent.atomic.AtomicReference<>(0.0);

        return Command.build()
                .setStart(() -> {
                    long now = System.nanoTime();
                    startNs.set(now);
                    lastSeenNs.set(now);
                    arrivals.set(0);
                    budget.set(Math.min(AutoTune.pollenMaxTargets, possessionHeadroom()));
                    following.set(false);
                    finalApproach.set(false);
                    dwelling.set(false);
                    dwellTarget.set(null);
                    blocked.set(false);
                    stillCount.set(0);
                    targetBall.set(null);
                    ignoredBalls.clear();
                    scanning.set(enableScanning);
                    scanRestarted.set(false);
                    scanStep.set(0);
                    settledFrames.set(0);
                    scanStartNs.set(now);
                    scanTargetHeading.set(follower.pose().heading());
                    ramp.set(ramp.off());
                    intake.setThrottle(1);
                })
                .setExecute(() -> {
                    intake.setThrottle(1);
                    if (pollenFinder == null || !pollenFinder.isReady()) return;

                    if (pollenFinder.hasPollen()) {
                        lastSeenNs.set(System.nanoTime());
                        seenOut.set(true);
                    }

                    if (scanning.get()) {
                        Pose cur0 = follower.pose();
                        boolean anyUnignored = false;
                        for (Pose p : pollenFinder.pollens()) {
                            boolean ignored = false;
                            for (Pose ig : ignoredBalls) {
                                if (Math.hypot(p.x() - ig.x(), p.y() - ig.y()) < 4) { ignored = true; break; }
                            }
                            if (!ignored) { anyUnignored = true; break; }
                        }
                        if (anyUnignored) {
                            // Ball in view: stop spinning and let the chase below drive to it.
                            scanning.set(false);
                            follower.hold(cur0);
                            return;
                        }
                        double scanElapsedMs = (System.nanoTime() - scanStartNs.get()) * 1e-6;
                        if (scanElapsedMs >= AutoTune.scanTimeoutMs) {
                            blocked.set(true);
                            return;
                        }
                        double targetHeading = scanTargetHeading.get();
                        double err = Math.abs(Util.wrapRad(targetHeading - cur0.heading()));
                        if (err < Math.toRadians(AutoTune.scanStepToleranceDeg)) {
                            if (settledFrames.incrementAndGet() >= Math.max(1, AutoTune.scanSettleFrames)) {
                                settledFrames.set(0);
                                if (scanStep.incrementAndGet() >= Math.max(1, AutoTune.scanSteps)) {
                                    scanning.set(false);
                                    blocked.set(true);
                                    return;
                                }
                                scanTargetHeading.set(targetHeading
                                        + Math.toRadians(360.0 / Math.max(1, AutoTune.scanSteps)));
                            }
                        } else {
                            settledFrames.set(0);
                        }
                        follower.hold(new Pose(cur0.x(), cur0.y(), scanTargetHeading.get()));
                        return;
                    }

                    if (dwelling.get()) {
                        // Stationary intake dwell at a ball stop: give the intake real time
                        // to pull the ball in before judging success (previously the final
                        // segment completion was judged instantly, with no dwell at all).
                        if ((System.nanoTime() - dwellStartNs.get()) * 1e-6 >= AutoTune.intakeDwellMs) {
                            dwelling.set(false);
                            verifying.set(true);
                            verifyStartNs.set(System.nanoTime());
                        }
                        return;
                    }

                    if (verifying.get()) {
                        // Post-dwell verification: wait for physics step to capture the ball.
                        // The detector lags by one physics step. Check if the ball is GONE from its
                        // original position (dwellTarget). If the detector no longer sees a ball
                        // at that position, the intake captured it.
                        if ((System.nanoTime() - verifyStartNs.get()) * 1e-6 >= 0.1) { // 100ms = ~5 loop cycles
                            verifying.set(false);
                            Pose dt = dwellTarget.get();
                            boolean ballStillThere = false;
                            if (dt != null) {
                                for (Pose p : pollenFinder.pollens()) {
                                    if (Math.hypot(p.x() - dt.x(), p.y() - dt.y()) < 8) { // tighter threshold
                                        ballStillThere = true;
                                        break;
                                    }
                                }
                            }
                            if (ballStillThere) {
                                // Ball still detected at original position -> not captured
                                ignoredBalls.add(dt);
                            } else {
                                // Ball no longer detected at original position -> captured
                                arrivals.incrementAndGet();
                                arrivalsOut.incrementAndGet();
                                estimatedBalls = Math.min(AutoTune.maxPossession, estimatedBalls + 1);
                            }
                            targetBall.set(null);
                            finalApproach.set(false);
                        }
                        // Hold position during verification
                        follower.hold(follower.pose());
                        return;
                    }

                    if (follower.isBusy()) return;

                    if (following.getAndSet(false)) {
                        Pose tb = targetBall.get();
                        // Same-ball match with a 6in gate (projection jitter at 20deg is a
                        // few inches; clustered balls are ~5in apart, so the old 3in-nearest
                        // check misread the next ball as this one and ended the stop).
                        Pose sameBall = null;
                        if (tb != null) {
                            for (Pose p : pollenFinder.pollens()) {
                                if (Math.hypot(p.x() - tb.x(), p.y() - tb.y()) < 6) { sameBall = p; break; }
                            }
                        }
                        boolean stillThere = sameBall != null;

                        if (!finalApproach.get() && AutoTune.slowApproachEnabled) {
                            // Stage 1 done: we stopped at the pre-stop short of the ball by
                            // design. NEVER count a pickup here: if the ball's projection
                            // merely shifted >6in during stage 1, the old same-ball check
                            // phantom-counted it and burned the budget without intaking.
                            // Proceed to the final segment toward the currently-nearest
                            // un-ignored ball, or re-scan if sight was lost entirely.
                            Pose nb = stillThere ? sameBall : null;
                            if (nb == null) {
                                for (Pose p : pollenFinder.pollens()) {
                                    boolean ignored = false;
                                    for (Pose ig : ignoredBalls) {
                                        if (Math.hypot(p.x() - ig.x(), p.y() - ig.y()) < 4) { ignored = true; break; }
                                    }
                                    if (!ignored) { nb = p; break; }
                                }
                            }
                            if (nb == null) {
                                scanning.set(true);
                                scanStep.set(0);
                                settledFrames.set(0);
                                scanStartNs.set(System.nanoTime());
                                scanTargetHeading.set(follower.pose().heading());
                                targetBall.set(null);
                                return;
                            }
                            targetBall.set(nb);
                            finalApproach.set(true);
                            Pose curStop = follower.pose();
                            double b2 = Math.atan2(nb.y() - curStop.y(), nb.x() - curStop.x());
                            Pose finalStop = new Pose(
                                    nb.x() - Math.cos(b2) * AutoTune.pollenStopShortIn,
                                    nb.y() - Math.sin(b2) * AutoTune.pollenStopShortIn,
                                    b2);
                            if (Math.hypot(finalStop.x() - curStop.x(), finalStop.y() - curStop.y()) > 2) {
                                follower.follow(pathTo(curStop, finalStop));
                                following.set(true);
                            } else {
                                blocked.set(true);
                            }
                            return;
                        }

                        // Final segment done: dwell stationary with the intake on before
                        // judging (handled at the top of execute). No instant count/ignore.
                        if (tb != null) {
                            dwelling.set(true);
                            dwellStartNs.set(System.nanoTime());
                            dwellTarget.set(tb);
                            follower.hold(follower.pose());
                            return;
                        }
                    }

                    // Nearest visible ball that is not on this stop's ignore list. Finder
                    // returns poses sorted nearest-first.
                    Pose ball = null;
                    for (Pose p : pollenFinder.pollens()) {
                        boolean ignored = false;
                        for (Pose ig : ignoredBalls) {
                            if (Math.hypot(p.x() - ig.x(), p.y() - ig.y()) < 4) { ignored = true; break; }
                        }
                        if (!ignored) { ball = p; break; }
                    }
                    // Target stickiness: keep chasing the ball we already committed to while
                    // it remains visible. Re-picking the nearest every replan makes the robot
                    // dart between two balls as projected distances jitter (20deg far balls
                    // swing by tens of inches between frames).
                    Pose lockedBall = targetBall.get();
                    if (lockedBall != null && ball != null) {
                        for (Pose p : pollenFinder.pollens()) {
                            boolean ignored = false;
                            for (Pose ig : ignoredBalls) {
                                if (Math.hypot(p.x() - ig.x(), p.y() - ig.y()) < 4) { ignored = true; break; }
                            }
                            if (!ignored && Math.hypot(p.x() - lockedBall.x(), p.y() - lockedBall.y()) < 4) {
                                ball = p;
                                break;
                            }
                        }
                    }
                    if (ball == null) {
                        // Visible un-ignored balls are gone: spin again to look beside/behind
                        // the robot (demo-style continuous re-acquire). Repeatable after each
                        // pickup; the scan itself blocks the stop when a full turn finds none.
                        if (AutoTune.scanEnabled && arrivals.get() > 0) {
                            scanRestarted.set(true);
                            scanning.set(true);
                            scanStep.set(0);
                            settledFrames.set(0);
                            scanStartNs.set(System.nanoTime());
                            scanTargetHeading.set(follower.pose().heading());
                        } else if (!ignoredBalls.isEmpty()) {
                            blocked.set(true);
                        }
                        return;
                    }

                    Pose cur = follower.pose();

                    // Rule: never cross the middle line. The finder already filters by side;
                    // this re-checks the actual target so a stale pose cannot send us across.
                    if (!pollenFinder.isOnRobotSide(ball.x(), ball.y(), cur)) return;
                    double dx = ball.x() - cur.x();
                    double dy = ball.y() - cur.y();
                    double bearing = Math.atan2(dy, dx);
                    Pose stop = new Pose(
                            ball.x() - Math.cos(bearing) * AutoTune.pollenStopShortIn,
                            ball.y() - Math.sin(bearing) * AutoTune.pollenStopShortIn,
                            bearing);

                    if (Math.hypot(stop.x() - cur.x(), stop.y() - cur.y()) > AutoTune.minDriveToBallIn) {
                        // Slowed approach: far targets first drive to a pre-stop short of the
                        // stop; the short final segment from rest is braking-limited (see
                        // preStopFor). Near targets go direct (already a short segment).
                        // pathTo also clamps the destination inside the walls and detours
                        // around the hive frame, so neither can be rammed at speed.
                        if (AutoTune.slowApproachEnabled && !finalApproach.get()
                                && Math.hypot(stop.x() - cur.x(), stop.y() - cur.y()) > AutoTune.slowApproachIn) {
                            follower.follow(pathTo(cur, preStopFor(cur, stop)));
                        } else {
                            follower.follow(pathTo(cur, stop));
                            finalApproach.set(true);
                        }
                        following.set(true);
                        stillCount.set(0);
                        targetBall.set(ball);
                    } else {
                        // Already at the stop: dwell with intake on before judging this ball
                        // (handled at the top of execute on the next loops).
                        if (!dwelling.get()) {
                            dwelling.set(true);
                            dwellStartNs.set(System.nanoTime());
                            dwellTarget.set(ball);
                            follower.hold(cur);
                        }
                        return;
                    }
                })
                .setDone(() -> {
                    double elapsedMs = (System.nanoTime() - startNs.get()) * 1e-6;
                    double unseenMs = (System.nanoTime() - lastSeenNs.get()) * 1e-6;
                    boolean readyNow = pollenFinder != null && pollenFinder.isReady();
                    double stopBudgetMs = AutoTune.scanEnabled
                            ? Math.max(AutoTune.pollenChaseTimeoutMs, AutoTune.scanTimeoutMs)
                            : AutoTune.pollenChaseTimeoutMs;
                    if (customChaseTimeoutMs > 0) stopBudgetMs = customChaseTimeoutMs;
                    return blocked.get()
                            || elapsedMs >= stopBudgetMs
                            || arrivals.get() >= budget.get()
                            // No-see give-up only counts once the finder is up; right after
                            // init the Limelight is still reloading its neural pipeline and
                            // legitimately returns invalid results for a short grace period.
                            // It also must not fire mid-scan (follower briefly settles between steps).
                            || (readyNow && !scanning.get() && unseenMs >= AutoTune.pollenNoSeeGiveUpMs && !follower.isBusy())
                            || (!readyNow && elapsedMs >= 2500);
                })
                .setEnd(c -> {
                    intake.setThrottle(0);
                    follower.hold(follower.pose());
                    customChaseTimeoutMs = 0;
                });
    }

    /** Search pose in front of one hive opening (same alliance side of the x=72 midline). */
    protected Pose searchPoseFor(String location) {
        Pose goal = Context.HiveLocations.get(poseAlliance(), location);
        if (goal == null) return null;

        double side = poseAlliance() == Context.Alliance.BLUE ? 1 : -1;
        double x = goal.x() + side * AutoTune.hiveSearchBackOffIn;
        double y = goal.y() + (goal.y() < 72 ? -1 : 1) * AutoTune.hiveSearchOutwardIn;
        double heading = Math.atan2(goal.y() - y, goal.x() - x);
        return new Pose(x, y, heading);
    }

    /** Search pose in front of the other hive opening. */
    protected Pose otherHiveSearchPose() {
        return searchPoseFor(Context.HiveLocations.opposite(runtime.location));
    }

    /** Search pose in front of the hive opening on the robot's current half (nearest spills first). */
    protected Pose nearestHiveSearchPose() {
        Pose pose = follower.pose();
        String here = Context.HiveLocations.sideForPose(pose, runtime.location);
        return searchPoseFor(here);
    }

    /**
     * Shooting spot on the middle tiles facing one hive end: centre clear of the frame base
     * by {@code shootingSpotDistanceIn} (south of the frame for Audience, north for Scoring),
     * aligned with that cell's goal x, heading at the cell. Garden is too far to shoot from,
     * so blocks are shot from these spots (mirrored by alliance via the goal).
     */
    protected Pose shootingSpotFor(String location) {
        Pose goal = Context.HiveLocations.get(poseAlliance(), location);
        if (goal == null) return null;

        boolean audience = compare(location, "Audience");
        double y = Context.FIELD_CENTER
                + (audience ? -1 : 1) * (Context.HiveLocations.FRAME_HALF_DEPTH_IN + AutoTune.shootingSpotDistanceIn);
        double heading = Math.atan2(goal.y() - y, 0);
        return new Pose(goal.x(), y, heading);
    }

    /** Side shooting/transit spot on the middle tiles beside the frame (alliance side), facing the hive centre. */
    protected Pose sideShootingSpot() {
        boolean blue = poseAlliance() == Context.Alliance.BLUE;
        double x = Context.FIELD_CENTER
                + (blue ? 1 : -1) * (Context.HiveLocations.FRAME_HALF_WIDTH_IN + AutoTune.shootingSpotDistanceIn);
        return new Pose(x, Context.FIELD_CENTER, blue ? Math.PI : 0);
    }

    /** Pollen collection spot: closer to hive frame (8in) to see spilled pollen from tips.
     *  The normal shooting spot (26in) is too far for the ground camera (~20in max range). */
    protected Pose pollenCollectionSpotFor(String location) {
        Pose goal = Context.HiveLocations.get(poseAlliance(), location);
        if (goal == null) return null;

        boolean audience = compare(location, "Audience");
        // 8 inches from frame base (inside camera range), aligned with cell x
        double y = Context.FIELD_CENTER
                + (audience ? -1 : 1) * (Context.HiveLocations.FRAME_HALF_DEPTH_IN + 8);
        double heading = Math.atan2(goal.y() - y, 0);
        return new Pose(goal.x(), y, heading);
    }

    /** Drives to {@link #otherHiveSearchPose()}, computed when it runs. */
    protected Command driveToOtherHiveSearch() {
        return driveToSearchPose(this::otherHiveSearchPose);
    }

    /** Drives to {@link #nearestHiveSearchPose()}, computed when it runs. */
    protected Command driveToNearestHiveSearch() {
        return driveToSearchPose(this::nearestHiveSearchPose);
    }

    /** Dynamic drive to a pose supplied at execution time. Refuses targets across the x=72 midline. */
    protected Command driveToSearchPose(java.util.function.Supplier<Pose> targetSupplier) {
        return driveToSearchPoseInternal(targetSupplier, true);
    }

    /** Variant that skips hive-frame obstacle clamping (for pollen collection spots at frame boundary). */
    protected Command driveToSearchPoseNoHiveClamp(java.util.function.Supplier<Pose> targetSupplier) {
        return driveToSearchPoseInternal(targetSupplier, false);
    }

    private Command driveToSearchPoseInternal(java.util.function.Supplier<Pose> targetSupplier, boolean applyHiveClamp) {
        final AtomicLong startNs = new AtomicLong();
        final java.util.concurrent.atomic.AtomicReference<Pose> target =
                new java.util.concurrent.atomic.AtomicReference<>();

        return Command.build()
                .setStart(() -> {
                    ramp.set(off());
                    startNs.set(System.nanoTime());
                    Pose search = targetSupplier.get();
                    Pose cur = follower.pose();
                    // Hive-frame obstacle: pull the search pose outside the inflated footprint
                    // first (the old 16in backoff still put the robot's nose on the frame).
                    if (search != null && applyHiveClamp) search = insideField(outsideHive(search));
                    else if (search != null) search = insideField(search);
                    // x-midline rule applies to every search pose too; refuse rather than cross.
                    if (search == null || pollenFinder == null
                            || !pollenFinder.isOnAllianceSide(search.x(), cur)) {
                        target.set(null);
                        return;
                    }
                    target.set(search);
                    if (Math.hypot(search.x() - cur.x(), search.y() - cur.y())
                            > AutoTune.handoffToleranceIn) {
                        follower.follow(applyHiveClamp ? pathTo(cur, search) : pathToNoHiveClamp(cur, search));
                    }
                })
                .setExecute(() -> { })
                .setDone(() -> {
                    Pose search = target.get();
                    if (search == null) return true;
                    double elapsedMs = (System.nanoTime() - startNs.get()) * 1e-6;
                    return elapsedMs >= AutoTune.longPathTimeoutMs
                            || (elapsedMs > 150 && (!follower.isBusy()
                                    || atPose(search, AutoTune.handoffToleranceIn)));
                })
                .setEnd(c -> {
                    Pose search = target.get();
                    follower.hold(search != null ? search : follower.pose());
                });
    }

    /**
     * One pollen sweep: chase at the current spot, then (while there is possession headroom)
     * relocate to the other hive area and chase again, then the garden. A hive area may have
     * no pollen under it (spills/leftovers are elsewhere), so stops are tried in order and
     * empty ones are left quickly via the no-see give-up.
     */
    private boolean finderReady() {
        return pollenFinder != null && pollenFinder.isReady();
    }

    protected Command pollenSweep(AtomicInteger arrivals, AtomicBoolean seen) {
        return sequential(
                chasePollens(arrivals, seen),
                // Relocating only makes sense with a working finder: with a blind/misconfigured
                // Limelight this used to tour hive -> garden doing nothing at every stop.
                // Nearest hive first: after Solo A the freshest spills are under the hive end
                // the robot just shot from; the far end and garden are fallback stops.
                onlyIf(() -> AutoTune.pollenRelocateEnabled && finderReady() && possessionHeadroom() > 0,
                        driveToNearestHiveSearch()),
                onlyIf(() -> AutoTune.pollenRelocateEnabled && finderReady() && possessionHeadroom() > 0,
                        chasePollens(arrivals, seen)),
                onlyIf(() -> AutoTune.pollenRelocateEnabled && finderReady() && possessionHeadroom() > 0,
                        driveToOtherHiveSearch()),
                onlyIf(() -> AutoTune.pollenRelocateEnabled && finderReady() && possessionHeadroom() > 0,
                        chasePollens(arrivals, seen)),
                onlyIf(() -> AutoTune.pollenSearchGarden && finderReady() && possessionHeadroom() > 0,
                        driveToSearchPose(() -> paths == null ? null : paths.gardenPose)),
                onlyIf(() -> AutoTune.pollenSearchGarden && finderReady() && possessionHeadroom() > 0,
                        chasePollens(arrivals, seen))
        );
    }

    /** Gated single pollen sweep for routines: only runs while enabled, with time to spare. */
    protected Command chasePollensRoutine() {
        final AtomicInteger arrivals = new AtomicInteger();
        final AtomicBoolean seen = new AtomicBoolean();

        return gated(AutoTune.pollenMinSecLeft,
                onlyIf(() -> AutoTune.pollenChaseEnabled, pollenSweep(arrivals, seen)),
                () -> { });
    }

    /** One tip-loop block: shoot the carried balls (3-4) at the upward cell, then let the hive settle. */
    protected Command shootTipBlock() {
        return sequential(
                instant(() -> {
                    tipLoopAimActive = true;
                    ramp.set(ramp.on());
                }),
                spin(true),
                shoot(AutoTune.tipBlockFeedMs, AutoTune.maxPossession, AutoTune.tipBlockDryMs),
                instant(() -> tipLoopAimActive = false),
                waitMs(AutoTune.tipSettleMs),
                stopSpinUnlessKept()
        );
    }

    /** Shoot with tip-aware aiming (uses webcam tip parity to pick upward cell). */
    protected Command shootTipAware(double ms, int expectedBalls, double dryMs) {
        return sequential(
                instant(() -> {
                    tipLoopAimActive = true;
                    ramp.set(ramp.on());
                }),
                spin(true),
                shoot(ms, expectedBalls, dryMs),
                instant(() -> tipLoopAimActive = false),
                waitMs(AutoTune.tipSettleMs),
                stopSpinUnlessKept()
        );
    }

    /** Default tip-aware shoot with tuned timings. */
    protected Command shootTipAware() {
        return shootTipAware(AutoTune.tipBlockFeedMs, AutoTune.maxPossession, AutoTune.tipBlockDryMs);
    }

    /**
     * One hive end of the tip cycle, at execution-time location {@code locSupplier}:
     * drive to that end's middle-tile shooting spot (outside route around the frame),
     * spin-scan/collect there; if nothing was found there and the garden has not been
     * intaked yet this cycle, detour to the garden, collect, and return to the spot;
     * then, if carrying at least a block, check the webcam tip state (aim follows tip
     * parity in {@link #aim()}) and shoot the upward-facing cell from the spot.
     */
    protected Command tipEndStage(java.util.function.Supplier<String> locSupplier,
                                  AtomicBoolean gardenDone,
                                  AtomicInteger arrivals,
                                  AtomicBoolean seen) {
        final AtomicInteger stageStart = new AtomicInteger();
        final java.util.concurrent.atomic.AtomicReference<String> endLoc =
                new java.util.concurrent.atomic.AtomicReference<>();
        // Gates latch once at entry: onlyIf() races against its condition, so a condition
        // that flips inside the gated stage (gardenDone, arrivals, estimatedBalls) would
        // cancel the stage mid-flight. Evaluate into a latch first, then gate on the latch.
        final AtomicBoolean gardenGo = new AtomicBoolean();
        final AtomicBoolean blockGo = new AtomicBoolean();

        return sequential(
                instant(() -> {
                    endLoc.set(locSupplier.get());
                    stageStart.set(arrivals.get());
                }),
                driveToSearchPose(() -> shootingSpotFor(endLoc.get())),
                chasePollens(arrivals, seen),
                instant(() -> gardenGo.set(AutoTune.pollenSearchGarden && !gardenDone.get() && finderReady()
                        && arrivals.get() == stageStart.get() && possessionHeadroom() > 0)),
                onlyIf(() -> gardenGo.get(),
                        sequential(
                                instant(() -> gardenDone.set(true)),
                                // Offset toward field centre: a full spin at the garden pose
                                // itself (12.7, 8.2) sweeps the nose into the south/west walls.
                                driveToSearchPose(() -> {
                                    if (paths == null || paths.gardenPose == null) return null;
                                    Pose g = paths.gardenPose;
                                    double ox = g.x() < Context.FIELD_CENTER ? 10 : -10;
                                    double oy = g.y() < Context.FIELD_CENTER ? 10 : -10;
                                    return new Pose(g.x() + ox, g.y() + oy, g.heading());
                                }),
                                chasePollens(arrivals, seen),
                                driveToSearchPose(() -> shootingSpotFor(endLoc.get()))
                        )),
                instant(() -> blockGo.set(estimatedBalls >= AutoTune.tipMinBlockBalls)),
                onlyIf(() -> blockGo.get(), shootTipBlock()),

                // After shooting, drive closer to hive (8in from frame) to collect spilled pollen
                // The shooting spot (26in) is too far for ground camera to see spills at cell mouth.
                // Skip hive-frame clamp: pollen collection spots sit at the frame boundary (8in out).
                // Use longer timeout (8s) for drive + scan + intake at collection spot.
                onlyIf(() -> AutoTune.pollenChaseEnabled && finderReady() && possessionHeadroom() > 0,
                        sequential(
                                driveToSearchPoseNoHiveClamp(() -> pollenCollectionSpotFor(endLoc.get())),
                                chasePollensWithTimeout(arrivals, seen, AutoTune.pollenCollectionTimeoutMs)
                        )),

                // Outside transit between ends: side spot on the middle tiles,
                // collecting anything that fell on the arena side en route.
                onlyIf(() -> AutoTune.pollenRelocateEnabled && finderReady()
                                && possessionHeadroom() > 0,
                        sequential(
                                driveToSearchPose(this::sideShootingSpot),
                                chasePollens(arrivals, seen)
                        ))
        );
    }

    /**
     * Tip cycle for the tail of auto (after the fixed route's 2 tips), and the whole of
     * Test Solo C. Per cycle, nearest hive end first:
     * drive to its shooting spot, spin-search/collect floor pollen, garden detour only if
     * that end found nothing (once per routine), shoot a block at the upward-facing cell
     * (webcam tip parity decides which cell is up); transit to the other end via the
     * outside corridor side spot, collecting perimeter pollen there, and repeat.
     * Repeats while balls are being found, until the time cut; parks (early) only if a
     * full cycle spin-scanned every stop and saw no ball at all.
     */
    protected Command tipLoopRoutine() {
        final AtomicInteger arrivals = new AtomicInteger();
        final AtomicBoolean seen = new AtomicBoolean();
        final AtomicBoolean gardenDone = new AtomicBoolean(false);
        final AtomicBoolean loopDone = new AtomicBoolean(false);
        final AtomicBoolean cycleProgressed = new AtomicBoolean(true);
        final AtomicInteger cycleStart = new AtomicInteger();
        final AtomicInteger cycleHeadroom = new AtomicInteger();
        final AtomicInteger dryCycles = new AtomicInteger();
        final java.util.concurrent.atomic.AtomicReference<String> firstEnd =
                new java.util.concurrent.atomic.AtomicReference<>();

        final AtomicBoolean cycleGo = new AtomicBoolean();
        List<Command> cycles = new ArrayList<>();
        for (int i = 0; i < Math.max(1, AutoTune.tipLoopMaxBlocks); i++) {
            // Gate latches at cycle entry (see tipEndStage note): the entry instant resets
            // cycleProgressed, which must NOT be able to cancel the cycle it just started.
            // With startingBalls=0 that race cancelled every cycle on its first loop
            // iteration - straight to park.
            cycles.add(sequential(
                    instant(() -> {
                        // Always run cycles to collect pollen; shooting is gated inside tipEndStage via blockGo.
                        // Only stop if loop is done, no possession headroom, or finder not ready.
                        cycleGo.set(!loopDone.get()
                                && possessionHeadroom() > 0
                                && finderReady());
                        // Nearest end first, recomputed each cycle (robot ends a
                        // cycle at the far end; cycle 2 should start there).
                        firstEnd.set(Context.HiveLocations.sideForPose(
                                follower.pose(), runtime.location));
                        cycleStart.set(arrivals.get());
                        cycleProgressed.set(false);
                        cycleHeadroom.set(possessionHeadroom());
                        seen.set(false);
                    }),
                    onlyIf(() -> cycleGo.get(),
                    sequential(
                            tipEndStage(firstEnd::get, gardenDone, arrivals, seen),
                            // Outside transit between ends: side spot on the middle tiles,
                            // collecting anything that fell on the arena side en route.
                            onlyIf(() -> AutoTune.pollenRelocateEnabled && finderReady()
                                            && possessionHeadroom() > 0,
                                    sequential(
                                            driveToSearchPose(this::sideShootingSpot),
                                            chasePollens(arrivals, seen)
                                    )),
                            tipEndStage(() -> Context.HiveLocations.opposite(firstEnd.get()),
                                    gardenDone, arrivals, seen),
                            instant(() -> {
                                boolean gotNew = arrivals.get() > cycleStart.get();
                                cycleProgressed.set(gotNew);
                                boolean searched = cycleHeadroom.get() > 0;
                                if (gotNew) {
                                    dryCycles.set(0);
                                } else if (searched && !seen.get()) {
                                    // Every stop spin-scanned a full turn and the finder
                                    // saw no ball at all anywhere: done, park.
                                    loopDone.set(true);
                                } else if (searched && seen.get() && dryCycles.incrementAndGet() >= 2) {
                                    loopDone.set(true);
                                }
                            })
                    ))));
        }

        List<Command> stages = new ArrayList<>();
        // Preloads may sit on the tiles, not in the shooter (only 2 of 4 launched when we
        // shot blind): intake dwell first so all 4 are queued before the opening block.
        // Latched gate (estimate drops when the feed ends - must not cancel our own stage).
        final AtomicBoolean preloadGo = new AtomicBoolean();
        stages.add(sequential(
                instant(() -> preloadGo.set(estimatedBalls >= AutoTune.tipMinBlockBalls)),
                onlyIf(() -> preloadGo.get(),
                        sequential(
                                instant(() -> ramp.set(ramp.on())),
                                setIntake(1),
                                waitMs(AutoTune.preloadDwellMs),
                                setIntake(0),
                                shootTipBlock()
                        ))));
        stages.addAll(cycles);

        return gated(AutoTune.tipLoopMinSecLeft, AutoTune.tipLoopCutSec,
                onlyIf(() -> AutoTune.tipLoopEnabled && AutoTune.pollenChaseEnabled,
                        sequential(stages.toArray(new Command[0]))),
                () -> { });
    }

    // --- Endgame (last 3 s): shoot what is left, then park ---

    private final AtomicBoolean endgameFired = new AtomicBoolean(false);

    /** Watcher scheduled next to the plan: fires at {@code endgameTriggerSec}, stops the plan, then runs {@link #endgameRoutine()}. */
    protected Command endgameTrigger() {
        return sequential(
                waitUntil(() -> secondsLeft() <= AutoTune.endgameTriggerSec),
                instant(() -> {
                    endgameFired.set(true);
                    intake.setThrottle(0);
                    follower.hold(follower.pose());
                }),
                endgameRoutine()
        );
    }

    /** Shoot every remaining ball (up to the 4-possession cap, time-boxed), then drive to park. */
    protected Command endgameRoutine() {
        return sequential(
                instant(() -> {
                    tippedAimActive = false;
                    ramp.set(ramp.on());
                }),
                spin(true),
                // Skip the shot entirely when carrying nothing: an empty feed would burn the
                // whole shoot budget and steal the time needed to actually reach park.
                onlyIf(() -> estimatedBalls > 0,
                        race(
                                shoot(AutoTune.endgameFeedMs, AutoTune.maxPossession),
                                waitMs(AutoTune.endgameShootBudgetMs)
                        )),
                stopSpin(),
                driveToParkPose(),
                finishRoutine()
        );
    }

    /** Dynamic drive from wherever we are to the park pose (LOADING ZONE), computed when it runs. */
    protected Command driveToParkPose() {
        final AtomicLong startNs = new AtomicLong();
        final java.util.concurrent.atomic.AtomicReference<Pose> park =
                new java.util.concurrent.atomic.AtomicReference<>();

        return Command.build()
                .setStart(() -> {
                    startNs.set(System.nanoTime());
                    Pose target = paths == null ? null : paths.parkPoseA;
                    if (target != null) target = outsideHive(target);
                    park.set(target);
                    if (target == null) return;
                    Pose cur = follower.pose();
                    if (Math.hypot(target.x() - cur.x(), target.y() - cur.y())
                            > AutoTune.endgameParkToleranceIn) {
                        follower.follow(pathTo(cur, target));
                    }
                })
                .setExecute(() -> { })
                .setDone(() -> {
                    Pose target = park.get();
                    if (target == null) return true;
                    double elapsedMs = (System.nanoTime() - startNs.get()) * 1e-6;
                    return secondsLeft() <= 0.05
                            || (elapsedMs > 150 && (!follower.isBusy()
                                    || atPose(target, AutoTune.endgameParkToleranceIn)));
                })
                .setEnd(c -> {
                    Pose target = park.get();
                    if (target != null) follower.hold(target);
                });
    }

    /** True only when the webcam has confirmed (latched) that the hive is tipped. */
    protected boolean hiveTipped() {
        return hiveCamera != null && hiveCamera.isTippedConfirmed();
    }

    /**
     * Extra volley at the tipped hive: flips the aim goal for this volley only (see {@link #aim()}),
     * spins up and feeds {@code tippedExtraBalls} balls. Wrap in {@code onlyIf(this::hiveTipped, ...)}.
     */
    protected Command tippedVolleyRoutine() {
        return sequential(
                instant(() -> tippedAimActive = true),
                spin(true),
                shoot(AutoTune.tippedFeedMs, AutoTune.tippedExtraBalls),
                instant(() -> tippedAimActive = false),
                stopSpinUnlessKept()
        );
    }

    /** Waits for the flywheel and turret (with a timeout), then feeds for {@code shootMs}. */
    protected Command shoot() {
        return shoot(AutoTune.shootMs);
    }

    protected Command shoot(double ms) {
        return shoot(ms, AutoTune.balls);
    }

    protected Command shoot(double ms, int expectedBalls) {
        return shoot(ms, expectedBalls, AutoTune.dryFeedMs);
    }

    protected Command shoot(double ms, int expectedBalls, double dryMs) {
        return sequential(
                faceShot(),
                race(waitUntil(this::readyToShoot), waitMs(AutoTune.readyTimeoutMs)),
                waitMs(AutoTune.delayShootMs),
                feed(ms, expectedBalls, dryMs)
        );
    }

    protected Command feed() {
        return feed(AutoTune.shootMs);
    }

    protected Command feed(double ms) {
        return feed(ms, AutoTune.balls);
    }

    protected Command feed(double ms, int expectedBalls) {
        return feed(ms, expectedBalls, AutoTune.dryFeedMs);
    }

    protected Command feed(double ms, int expectedBalls, double dryMs) {
        final AtomicLong startNs = new AtomicLong();
        final java.util.concurrent.atomic.AtomicBoolean feeding = new java.util.concurrent.atomic.AtomicBoolean();
        return infinite(() -> {
            boolean on;
            if (!feeding.get()) {
                on = canFeedNow();
                if (on) feeding.set(true);
            } else {
                on = canKeepFeeding();
                if (!on) {
                    feeding.set(false);
                }
            }
            shooter.setFeeding(on);
            intake.setThrottle(1);
        })
                .setStart(() -> {
                    startNs.set(System.nanoTime());
                    feeding.set(false);
                    shooter.resetShotCount();
                    intake.setThrottle(1);
                })
                .setDone(() -> volleyDone((System.nanoTime() - startNs.get()) * 1e-6, ms, expectedBalls, dryMs))
                .setEnd(c -> {
                    feeding.set(false);
                    shooter.setFeeding(false);
                    // Possession estimate: balls the RPM-dip counter saw leave are gone. A feed
                    // that counted zero launches means either the dips were missed (balls did
                    // leave) or nothing fed - either way, trusting a stale estimate would make
                    // later stages shoot phantom blocks, so zero it.
                    int fired = shooter.shotCount();
                    estimatedBalls = fired == 0 ? 0 : Math.max(0,
                            Math.min(AutoTune.maxPossession, estimatedBalls - fired));
                });
    }

    /** Ends at the time cap, or earlier once the RPM dips say every ball has left. */
    private boolean volleyDone(double elapsedMs, double capMs, int expectedBalls, double dryMs) {
        if (elapsedMs >= capMs) return true;
        if (!AutoTune.shotDetect || elapsedMs < AutoTune.minFeedMs) return false;

        int shots = shooter.shotCount();
        double idle = shooter.msSinceLastShot();

        boolean allOut = shots >= expectedBalls && idle >= AutoTune.shotSettleMs;
        boolean ranDry = shots > 0 && idle >= dryMs;

        return allOut || ranDry;
    }

    protected Command flowerSwitch() {
        return Command.build()
                .setExecute(ramp::alter)
                .setDone(() -> true);
    }

    protected Command followPath(String name) {
        return followPath(name, AutoTune.pathTimeoutMs, AutoTune.pathToleranceIn);
    }

    protected Command followPath(String name, double timeout) {
        return followPath(name, timeout, AutoTune.pathToleranceIn);
    }

    /** Ends on timeout or as soon as the robot is within {@code toleranceIn} of the end pose, then holds it. */
    protected Command followPath(String name, double timeoutMs, double toleranceIn) {
        final Path path = Operator.get(name);

        return sequential(
                race(
                        follow(follower, path),
                        race(
                                waitMs(timeoutMs),
                                waitUntil(() -> AutoTune.earlyFinish && atPose(path.endPose(), toleranceIn))
                        )
                ),
                instant(() -> {
                    if (AutoTune.holdAfterPath) follower.hold(path.endPose());
                })
        );
    }

    private boolean atPose(Pose target, double toleranceIn) {
        Pose pose = follower.pose();
        double headingErr = Math.toDegrees(Math.abs(Util.wrapRad(pose.heading() - target.heading())));

        return Math.hypot(pose.x() - target.x(), pose.y() - target.y()) < toleranceIn
                && headingErr < AutoTune.pathToleranceDeg;
    }

    protected Command setIntake(double power) {
        return instant(() -> intake.setThrottle(power));
    }



    protected Command stopSpinUnlessKept() {
        return instant(() -> {
            if (!AutoTune.keepSpinning) {
                autoSpin = false;
                shooter.brakeNow();
            }
        });
    }

    protected Command setRamp(double pos) {
        return instant(() -> ramp.set(pos));
    }

    protected double on() {
        return ramp.on();
    }

    protected double off() {
        return ramp.off();
    }

    protected Command setRampMax() {
        return instant(() -> ramp.maxUp());
    }

    protected Command stopSpin() {
        return instant(() -> {
            autoSpin = false;
            shooter.brakeNow();
        });
    }

    private void report() {
        // Telemetry formatting + dashboard canvas drawing every loop is a real Control Hub
        // tax at loop rate; ~every 4th loop is plenty for match telemetry.
        if ((++reportTick & 3) != 0) return;

        Pose pose = follower.pose();

        telemetry.addData("Time (s)", "%.1f", matchTimer.seconds());
        telemetry.addData("Time left (s)", "%.1f", secondsLeft());
        telemetry.addData("Pose", "%.1f, %.1f, %.0f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Follower busy", follower.isBusy());
        telemetry.addData("Location", runtime.location);

        if (shot != null) {
            telemetry.addData("Goal distance", shot.distance);
            telemetry.addData("Turret err", turret.getError());
            telemetry.addData("Turret cmd", turretCmd);
            telemetry.addData("SOTM lead (in)", shot.leadIn);
            telemetry.addData("SOTM tof (s)", "%.3f", shot.tof);
            telemetry.addData("SOTM vel (t/s)", "%.0f", shot.velocity);
            telemetry.addData("SOTM bias (deg)", "%.1f", sotm.bias());
            telemetry.addData("SOTM vx/vy", "%.1f/%.1f", sotm.vx(), sotm.vy());
        }

        telemetry.addData("Shots", shooter.shotCount());
        telemetry.addData("Balls carried (est.)", estimatedBalls + " / " + AutoTune.maxPossession);
        telemetry.addData("Endgame fired", endgameFired.get());

        telemetry.addData("Flywheel", shooter.Speed());
        telemetry.addData("Flywheel target", shooter.getTargetVelocity());
        telemetry.addData("Intake: ", intake.motor.getPower());
        telemetry.addData("flower servo: ", ramp.getPosition());
        telemetry.addData("Ready", readyToShoot());

        if (hiveCamera != null) {
            telemetry.addData("Webcam hive", hiveCamera.status());
            telemetry.addData("Hive tipped (latched)", hiveCamera.isTippedConfirmed());
            telemetry.addData("Tips confirmed", hiveCamera.getTipCount());
            telemetry.addData("Hive pitch dev deg", "%.1f", hiveCamera.getPitchDeviationDeg());
            telemetry.addData("Hive tags seen", hiveCamera.getVisibleHiveTags());
        }
        if (pollenFinder != null) {
            telemetry.addData("Ground LL", pollenFinder.status());
            telemetry.addData("Pollens raw/seen", pollenFinder.getRawDetections() + " / " + pollenFinder.count());
            telemetry.addData("Pollen rejects", pollenFinder.getRejectSummary());
            telemetry.addData("LL tune pitch/H", GroundPollenFinder.GroundLimelightTune.cameraPitchDownDeg
                    + " / " + GroundPollenFinder.GroundLimelightTune.cameraHeightIn);
            telemetry.addData("TipLoop gate", "en=" + AutoTune.tipLoopEnabled
                    + " chase=" + AutoTune.pollenChaseEnabled
                    + " secLeft=" + String.format("%.1f", secondsLeft())
                    + "/" + AutoTune.tipLoopMinSecLeft
                    + "/" + AutoTune.tipLoopCutSec);
            telemetry.addData("Nearest pollen (in)", "%.1f", pollenFinder.distanceToNearest());
        }

        telemetry.update();

        Drawing.drawDebug(follower);
    }

    public static class Operator {
        private PoseFactory poseFactory = PoseFactory.degrees();
        private boolean builded = false;

        public PoseFactory getFactory() {
            return poseFactory;
        }

        public void mirrorPose(Context ctx) {
            if (ctx.GlobalAlliance == Context.Alliance.BLUE) {
                poseFactory = poseFactory.mirrorX(72.0);
                poseFactory = poseFactory.mirrorY(72.0);
            }
        }

        // Make Poses Below

        public void build() {
            getter.clear();

            startPoseA = poseFactory.of(59, 8, 90);
            gardenPose = poseFactory.of(12.7, 8.2, 180);
            preFlowerScoring = poseFactory.of(49.8, 113, 90);
            flowerScoringPose = poseFactory.of(49.8, 131.7, 90);

            preFlowerAudience = poseFactory.of(26, 49.5, 180);
            flowerAudiencePose = poseFactory.of(12.5, 49.5, 180);

            preGardenPose = poseFactory.of(26, 8.7, 180);
            parkPoseA = poseFactory.of(11.4, 114, 0);
            scoringPose = poseFactory.of(52.25, 129, 270);

            Pose flowerToFlowerCtrl = poseFactory.of(18.2, 99, 0);
            Pose gardenToScoringCtrl = poseFactory.of(17.45, 80.7, 0);
            Pose flowerToFlowerCtrl2 = poseFactory.of(46.5, 105, 0);

            register("toGarden", line(preGardenPose, gardenPose).linear(preGardenPose, gardenPose));
            register("preGarden", line(startPoseA, preGardenPose).tangent());

            register("fromFlowerToFlower", curve(flowerAudiencePose, flowerToFlowerCtrl, flowerToFlowerCtrl2, flowerScoringPose).linear(flowerAudiencePose, flowerScoringPose));

            register("toScoring", curve(flowerAudiencePose, flowerToFlowerCtrl, flowerToFlowerCtrl2, scoringPose).linear(flowerAudiencePose, scoringPose));
            register("fromGardenScore", curve(gardenPose, gardenToScoringCtrl, scoringPose).reverseTangent());

            register("preFlowerScoring", line(scoringPose, preFlowerScoring).linear(scoringPose, preFlowerScoring));
            register("flowerScoring", line(preFlowerScoring, flowerScoringPose).linear(preFlowerScoring, flowerScoringPose));

            register("preFlowerAudience", line(startPoseA, preFlowerAudience).linear(startPoseA, preFlowerAudience));
            register("flowerAudience", line(preFlowerAudience, flowerAudiencePose).linear(preFlowerAudience, flowerAudiencePose));

            register("backupAudience", line(flowerAudiencePose, preFlowerAudience).linear(flowerAudiencePose, preFlowerAudience));
            register("backupScoring", line(flowerScoringPose, preFlowerScoring).linear(flowerScoringPose, preFlowerScoring));
            register("backupGarden", line(gardenPose, preGardenPose).linear(gardenPose, preGardenPose));

            register("ParkPose", line(flowerScoringPose, parkPoseA).linear(flowerScoringPose, parkPoseA));
            register("ParkFromScoring", line(scoringPose, parkPoseA).linear(scoringPose, parkPoseA));

            builded = true;
        }

        public Pose startPose() {
            return startPoseA;
        }

        public boolean ready() {
            return builded;
        }

        public static void register(String name, Path path) {
            getter.put(name, path);
        }

        public Command taskWait() {
            return waitUntil(this::ready);
        }

        public static Path get(String name) {
            Path path = getter.get(name);
            if (path == null) throw new IllegalStateException("Path not registered: " + name);
            return path;
        }

        public static int count() {
            return getter.size();
        }

        private static final HashMap<String, Path> getter = new HashMap<>();

        public Pose startPoseA;
        public Pose parkPoseA;
        public Pose gardenPose, scoringPose, preGardenPose, flowerScoringPose, preFlowerScoring;

        public Pose preFlowerAudience, flowerAudiencePose;
    }
}