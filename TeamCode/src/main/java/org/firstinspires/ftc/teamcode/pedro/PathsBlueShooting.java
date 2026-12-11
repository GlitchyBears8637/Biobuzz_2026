package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class PathsBlueShooting {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose start = poseFactory.of(84, 133, 270);
    private final Pose moveForwardToShootBLUE = poseFactory.of(84, 118, 270);
    private final Pose moveTowardsGardenBLUEStart = poseFactory.of(84, 118, 270);
    private final Pose moveTowardsGardenBLUE = poseFactory.of(120, 133, 360);
    private final Pose collectFromGardenBLUE = poseFactory.of(133, 133, 360);
    private final Pose moveToSecondShootBLUEStart = poseFactory.of(133, 133, 360);
    private final Pose moveToSecondShootBLUE = poseFactory.of(84, 24, 90);
    private final Pose moveToSecondShootBLUEControl1 = poseFactory.of(101.6832, 0, 0);
    private final Pose parkAfterShootBLUEStart = poseFactory.of(84, 24, 90);
    private final Pose parkAfterShootBLUE = poseFactory.of(133, 24, 90);

    public Path moveForwardToShootBLUE() {
        return Paths.line(start, moveForwardToShootBLUE).constant(moveForwardToShootBLUE);
    }

    public Path moveTowardsGardenBLUE() {
        return Paths.line(moveTowardsGardenBLUEStart, moveTowardsGardenBLUE).linear(moveTowardsGardenBLUEStart, moveTowardsGardenBLUE);
    }

    public Path collectFromGardenBLUE() {
        return Paths.line(moveTowardsGardenBLUE, collectFromGardenBLUE).constant(collectFromGardenBLUE);
    }

    public Path moveToSecondShootBLUE() {
        return Paths.curve(moveToSecondShootBLUEStart, moveToSecondShootBLUEControl1, moveToSecondShootBLUE).linear(moveToSecondShootBLUEStart, moveToSecondShootBLUE);
    }

    public Path parkAfterShootBLUE() {
        return Paths.line(parkAfterShootBLUEStart, parkAfterShootBLUE).linear(parkAfterShootBLUEStart, parkAfterShootBLUE);
    }
}
