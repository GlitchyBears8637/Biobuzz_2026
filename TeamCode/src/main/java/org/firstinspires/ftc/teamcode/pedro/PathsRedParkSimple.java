package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class PathsRedParkSimple {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(9, 118, 90);
    private final Pose moveFromParkSimpleRED = poseFactory.of(36, 118, 90);
    private final Pose moveBackSimpleRED = poseFactory.of(9, 118, 90);

    public Path moveFromParkSimpleRED() {
        return Paths.line(start, moveFromParkSimpleRED).constant(moveFromParkSimpleRED);
    }

    public Path moveBackSimpleRED() {
        return Paths.line(moveFromParkSimpleRED, moveBackSimpleRED).constant(moveBackSimpleRED);
    }
}
