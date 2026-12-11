package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class PathsRedParkSimple {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose start = poseFactory.of(11, 24, 0);
    private final Pose moveOutAndAlignRED = poseFactory.of(36, 48, 0);
    private final Pose parkInRedZone = poseFactory.of(14, 72, 0);

    public Path moveFromParkSimpleRED() {
        return Paths.line(start, moveOutAndAlignRED).constant(start);
    }

    public Path moveBackSimpleRED() {
        return Paths.line(moveOutAndAlignRED, parkInRedZone).constant(start);
    }
}
