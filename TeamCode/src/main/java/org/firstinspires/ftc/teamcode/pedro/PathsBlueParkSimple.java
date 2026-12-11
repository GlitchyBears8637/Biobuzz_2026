package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class PathsBlueParkSimple {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose start = poseFactory.of(133, 24, 0);
    private final Pose moveOutAndAlignBLUE = poseFactory.of(108, 48, 0);
    private final Pose parkInBlueZone = poseFactory.of(130, 72, 0);

    public Path moveFromParkSimpleBLUE() {
        return Paths.line(start, moveOutAndAlignBLUE).constant(start);
    }

    public Path moveBackSimpleBLUE() {
        return Paths.line(moveOutAndAlignBLUE, parkInBlueZone).constant(start);
    }
}
