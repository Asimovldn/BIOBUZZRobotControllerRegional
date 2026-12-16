package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Context;

/**
 * Blue-side Solo B using RED poses (same field-relative positions as Red Solo B - the team
 * runs Red poses on both sides in comp) but BLUE AprilTag clusters for webcam turret
 * correction/tip detection. Pose frame and cluster alliance are decoupled via
 * {@link #poseAlliance()}; select this OpMode for blue-side matches, no dashboard
 * changes needed during auto.
 */
@Autonomous(name = "Blue Solo B", group = "Auto")
public class BlueSoloB extends RedSoloB {

    @Override
    public Context.Alliance allianceForOpMode() {
        return Context.Alliance.BLUE;
    }

    @Override
    public Context.Alliance poseAlliance() {
        return Context.Alliance.RED;
    }
}
