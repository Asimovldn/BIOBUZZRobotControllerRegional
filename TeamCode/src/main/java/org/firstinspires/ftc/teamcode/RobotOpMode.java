package org.firstinspires.ftc.teamcode;

import androidx.annotation.NonNull;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.systems.hardware.Ramp;
import org.firstinspires.ftc.teamcode.systems.hardware.Intake;
import org.firstinspires.ftc.teamcode.systems.hardware.Shooter;
import org.firstinspires.ftc.teamcode.systems.hardware.Turret;
import org.firstinspires.ftc.teamcode.systems.hardware.core.Mechanism;
import org.firstinspires.ftc.teamcode.systems.vision.GroundPollenFinder;
import org.firstinspires.ftc.teamcode.systems.vision.HiveCamera;
import org.firstinspires.ftc.teamcode.util.LazyDrive;
import org.firstinspires.ftc.teamcode.util.Util;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

public class RobotOpMode extends OpMode {
    public Follower follower;
    public Turret turret;
    public Shooter shooter;
    public Intake intake;
    public Ramp ramp;
    /** Webcam AprilTag watcher (hive tipped?). Self-disables when the webcam is missing/misnamed. */
    public HiveCamera hiveCamera;
    /** Ground Limelight + Hive Vision pollen finder. Self-disables when missing/misconfigured. */
    public GroundPollenFinder pollenFinder;
    public Context.Alliance alliance;

    /** DO NOT EDIT, runtime is managed by RobotOpMode Context. Do not override */
    public Context runtime;

    public LazyDrive drivetrain;

    /** Override based on your OpMode, gets the Alliance from here */
    public Context.Alliance allianceForOpMode() {
        return Context.Alliance.RED;
    }

    /**
     * Alliance of the POSE FRAME (paths + hive goal positions). Defaults to the OpMode
     * alliance; Blue comp OpModes override this to RED (they run Red poses on the blue
     * side - only the AprilTag cluster changes), while {@link #allianceForOpMode()} stays
     * BLUE so webcam/turret tag selection follows the blue clusters. Poses are never
     * reset/mirrored based on cluster alliance.
     */
    public Context.Alliance poseAlliance() {
        return allianceForOpMode();
    }

    /** The field is rotationally symmetric, BLUE starts on the opposite side so its nearest hive opening is "Scoring". */
    public String locationForOpMode() {
        return allianceForOpMode() == Context.Alliance.BLUE ? "Scoring" : "Audience";
    }

    @Override
    public void init() {
        if (Context.runtime == null) {
            runtime = Context.fromOwner(new Util.Code("BASECLASS", "OpMode"), hardwareMap);
        } else {
            runtime = Context.runtime;
        }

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

        create();
    }

    /** Equivalent to init() */
    public void create() {

    }

    public void setup() {

    }

    @Override
    public void start() {
        setup();
        follower.update();
    }

    public Turret getTurret() {
        return turret;
    }

    public Shooter getShooter() { return shooter; }

    public Intake getIntake() { return intake; }

    public Follower getFollower() {
        if (runtime.follower == null || follower == null) {
            Pose carried = runtime.pose;

            follower = Constants.create(runtime.hardwareMap);
            if (carried != null) follower.setPose(carried);

            runtime.follower = follower;
        }

        return runtime.follower;
    }

    public void setAlliance(Context.Alliance alliance) {
        this.alliance = alliance;
        runtime.GlobalAlliance = alliance;
    }

    public Context.Alliance getAlliance() {
        return alliance;
    }

    public void drive(Gamepad gmp) {
        ManualDrive.driveOrHold(getFollower(), -gmp.left_stick_y, -gmp.left_stick_x, -gmp.right_stick_x);
    }

    public void drive(DrivePowers pwrs) {
        drivetrain.drive(getFollower(), pwrs);
    }

    public Command autoDrive(Gamepad gmp) {
        return Command.build()
                .setExecute(() -> drive(gmp))
                .setDone(() -> drivetrain.isDriving())
                .requiring(this);
    }

    public void fieldCentric(Gamepad gmp) {
        drivetrain.fieldCentric(getFollower(), -gmp.left_stick_y, -gmp.left_stick_x, -gmp.right_stick_x);
    }

    /**
     * Absolute turret angle (deg, robot-relative, +clockwise) that centres the nearest goal
     * hive tags in the webcam, or null when no fresh goal-tag frame is available.
     * Body-mounted webcam: {@code camYawRightDeg + bearing}. Turret-mounted: current turret
     * angle + bearing (the camera rotates with the turret, so this is mount-aware).
     */
    protected Double webcamVisionAngleAbs() {
        if (hiveCamera == null) return null;
        Double bearing = hiveCamera.consumeGoalBearingRightDeg();
        if (bearing == null) return null;
        return HiveCamera.Tune.webcamOnTurret
                ? turret.getAngle() + bearing
                : HiveCamera.Tune.camYawRightDeg + bearing;
    }

    /**
     * Blends a turret command toward {@code webcamAbsDeg} by the tuned gain, clamped to
     * {@code maxCorrectionDeg} per update. Null webcam angle = command unchanged. This is
     * the small continuous correction that keeps the turret on the goal tags between
     * odometry/SOTM updates - and it also replaces the Limelight fiducial bias feed when
     * the single Limelight is on the ground neural pipeline (see Auto.aim/teleop aim).
     */
    protected double applyWebcamCorrection(double turretCmdDeg, Double webcamAbsDeg) {
        if (HiveCamera.Tune.correctionGain <= 0) return turretCmdDeg;
        long now = System.nanoTime();
        if (webcamAbsDeg != null) {
            webcamAbsHeldDeg = webcamAbsDeg;
            webcamAbsStampNs = now;
        } else if (webcamAbsStampNs == 0
                || now - webcamAbsStampNs > WEBCAM_ABS_HOLD_NS) {
            return turretCmdDeg;
        }
        // Hold the last camera-derived angle between frames: the webcam runs at ~30 fps
        // while the control loop is ~50 Hz. Recomputing only on fresh frames made the
        // command snap between SOTM-only and webcam-corrected every other loop, which
        // spiked the turret error/lead and chattered the feeder.
        double delta = Util.wrapDeg(webcamAbsHeldDeg - turretCmdDeg);
        double corr = Range.clip(delta * HiveCamera.Tune.correctionGain,
                -HiveCamera.Tune.maxCorrectionDeg, HiveCamera.Tune.maxCorrectionDeg);
        return turretCmdDeg + corr;
    }

    private static final long WEBCAM_ABS_HOLD_NS = 200_000_000L;
    private double webcamAbsHeldDeg;
    private long webcamAbsStampNs;

    @Override
    public void loop() {
        updateSide();
        updateMechanisms();
        periodic();
        follower.update();

        runtime.update(alliance, null, follower.pose(), follower);
    }

    /** Aims at the hive on the half of the field the robot is on. Call before updateMechanisms() so the turret sees it this loop. */
    protected void updateSide() {
        runtime.location = Context.HiveLocations.sideForPose(follower.pose(), runtime.location);
    }

    /** Your Code Loop, called as {@code loop()}. */
    public void periodic() {

    }

    protected void updateMechanisms() {
        for (Mechanism mech : getMechanisms()) {
            mech.periodic();
        }
    }

    @NonNull
    public List<Mechanism> getMechanisms() {
        List<Mechanism> mechs = new ArrayList<>(Arrays.asList(intake, shooter, turret, ramp));
        if (hiveCamera != null) mechs.add(hiveCamera);
        if (pollenFinder != null) mechs.add(pollenFinder);
        return mechs;
    }

    @Override
    public void stop() {
        closeVision();
    }

    /** Releases the webcam portal / ground Limelight. Safe to call when vision is disabled. */
    protected void closeVision() {
        if (hiveCamera != null) hiveCamera.closePortal();
        if (pollenFinder != null) pollenFinder.stopLimelight();
    }

    /** Equivalent to super, use this to get access to ONLY {@code robotOpMode} methods */
    public RobotOpMode bot() { return this; }
}