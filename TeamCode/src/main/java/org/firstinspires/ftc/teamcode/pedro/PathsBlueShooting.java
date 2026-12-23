package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class PathsBlueShooting {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose start = poseFactory.of(84, 133, 270);
    private final Pose moveForwardToShootBLUE = poseFactory.of(84, 118, 270);
    private final Pose moveTowardsGardenBLUEStart = poseFactory.of(80, 126, 360);//changed from 118 to 126 and changed x from 84 to 80
    private final Pose moveTowardsGardenBLUE = poseFactory.of(118.0918, 128.7816, 360);//Changed y from 132.7816 to 128.7816
    private final Pose moveTowardsGardenBLUEControl1 = poseFactory.of(112.33, 105.31, 360);
    private final Pose collectFromGardenBLUE = poseFactory.of(115, 128.8511, 360);
    private final Pose moveTowardsSecondShootBLUEStart = poseFactory.of(133, 128.8511, 360);
    private final Pose moveTowardsSecondShootBLUE = poseFactory.of(108, 24, 90);
    private final Pose goToShootTwoBLUE = poseFactory.of(82, 9, 90);
    private final Pose goToShootTwoBLUEControl1 = poseFactory.of(78.4716, 41.795, 0);
    private final Pose parkAfterShootBLUEStart = poseFactory.of(82, 9, 90);
    private final Pose parkAfterShootBLUE = poseFactory.of(133, 24, 90);
    private final Pose parkAfterShootBLUEControl1 = poseFactory.of(87.6302, 35.4064, 0);

    public Path moveForwardToShootBLUE() {
        return Paths.line(start, moveForwardToShootBLUE).constant(moveForwardToShootBLUE);
    }

    public Path moveTowardsGardenBLUE() {
        return Paths.line(moveTowardsGardenBLUEStart, moveTowardsGardenBLUE).linear(moveTowardsGardenBLUEStart, moveTowardsGardenBLUE);
    }

    public Path collectFromGardenBLUE() {
        return Paths.line(moveTowardsGardenBLUE, collectFromGardenBLUE).constant(collectFromGardenBLUE);
    }

    public Path moveTowardsSecondShootBLUE() {
        return Paths.line(moveTowardsSecondShootBLUEStart, moveTowardsSecondShootBLUE).linear(moveTowardsSecondShootBLUEStart, moveTowardsSecondShootBLUE);
    }

    public Path goToShootTwoBLUE() {
        return Paths.curve(moveTowardsSecondShootBLUE, goToShootTwoBLUEControl1, goToShootTwoBLUE).constant(goToShootTwoBLUE);
    }

    public Path parkAfterShootBLUE() {
        return Paths.curve(parkAfterShootBLUEStart, parkAfterShootBLUEControl1, parkAfterShootBLUE).linear(parkAfterShootBLUEStart, parkAfterShootBLUE);
    }

    public Path moveToFixGardenBLUE() {
        return Paths.line(moveTowardsSecondShootBLUEStart, moveTowardsSecondShootBLUE).linear(moveTowardsSecondShootBLUEStart, moveTowardsSecondShootBLUE);
    }

    public Pose getMoveTowardsGardenBLUEControl1() {
        return moveTowardsGardenBLUEControl1;
    }
}
