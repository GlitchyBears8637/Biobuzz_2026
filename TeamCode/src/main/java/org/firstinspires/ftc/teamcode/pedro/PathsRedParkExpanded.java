package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class PathsRedParkExpanded {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(9, 72, 90);
    private final Pose parkOtherRED = poseFactory.of(9, 118, 90);

    public Path parkOtherRED() {
        return Paths.line(start, parkOtherRED).constant(parkOtherRED);
    }
}
