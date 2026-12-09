package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class PathsBlueParkExpanded {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(133, 72, 90);
    private final Pose parkOtherBLUE = poseFactory.of(133, 24, 270);

    public Path parkOtherBLUE() {
        return Paths.line(start, parkOtherBLUE).constant(parkOtherBLUE);
    }
}

