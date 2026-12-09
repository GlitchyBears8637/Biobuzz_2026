package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class PathsBlueParkSimple {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(133, 24, 90);
    private final Pose moveFromParkSimpleBLUE = poseFactory.of(108, 24, 270);
    private final Pose moveBackSimpleBLUE = poseFactory.of(133, 24, 270);

    public Path moveFromParkSimpleBLUE() {
        return Paths.line(start, moveFromParkSimpleBLUE).constant(moveFromParkSimpleBLUE);
    }

    public Path moveBackSimpleBLUE() {
        return Paths.line(moveFromParkSimpleBLUE, moveBackSimpleBLUE).constant(moveBackSimpleBLUE);
    }
}
