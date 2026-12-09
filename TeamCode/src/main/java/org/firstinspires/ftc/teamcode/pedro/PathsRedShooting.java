package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class PathsRedShooting {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(60, 9, 90);
    private final Pose moveForwardToShootRED = poseFactory.of(60, 24, 90);
    private final Pose moveTowardsGardenREDStart = poseFactory.of(60, 24, 90);
    private final Pose moveTowardsGardenRED = poseFactory.of(24, 9, 180);
    private final Pose collectFromGardenRED = poseFactory.of(9, 9, 180);
    private final Pose moveToSecondShootREDStart = poseFactory.of(9, 9, 180);
    private final Pose moveToSecondShootRED = poseFactory.of(60, 120, 270);
    private final Pose moveToSecondShootREDControl1 = poseFactory.of(39.0127, 141.5, 0);
    private final Pose parkAfterShootREDStart = poseFactory.of(60, 120, 270);
    private final Pose parkAfterShootRED = poseFactory.of(9, 118, 90);

    public Path moveForwardToShootRED() {
        return Paths.line(start, moveForwardToShootRED).constant(moveForwardToShootRED);
    }

    public Path moveTowardsGardenRED() {
        return Paths.line(moveTowardsGardenREDStart, moveTowardsGardenRED).linear(moveTowardsGardenREDStart, moveTowardsGardenRED);
    }

    public Path collectFromGardenRED() {
        return Paths.line(moveTowardsGardenRED, collectFromGardenRED).constant(collectFromGardenRED);
    }

    public Path moveToSecondShootRED() {
        return Paths.curve(moveToSecondShootREDStart, moveToSecondShootREDControl1, moveToSecondShootRED).linear(moveToSecondShootREDStart, moveToSecondShootRED);
    }

    public Path parkAfterShootRED() {
        return Paths.line(parkAfterShootREDStart, parkAfterShootRED).linear(parkAfterShootREDStart, parkAfterShootRED);
    }
}
