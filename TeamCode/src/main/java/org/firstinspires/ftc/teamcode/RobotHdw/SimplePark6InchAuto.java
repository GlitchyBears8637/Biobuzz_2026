package org.firstinspires.ftc.teamcode.RobotHdw;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * SimplePark6InchAuto
 * 
 * Dead-simple autonomous that drives the robot forward exactly 6 inches
 * to cross into the parking zone and stops.
 */
@Autonomous(name = "Auto: Simple Park (Forward 6 In)", group = "Autonomous", preselectTeleOp="GoBilda_Drive_Base")
public class SimplePark6InchAuto extends LinearOpMode {

    private final RobotHdw robot = new RobotHdw();
    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Start at (0, 0, 0°) facing forward
    private final Pose startPose = poseFactory.of(0, 0, 0);
    // Move forward 6 inches (+X)
    private final Pose parkPose = poseFactory.of(6, 0, 0);


    @Override
    public void runOpMode() throws InterruptedException {
        RobotLogger.start("SimplePark6Inch");

        try {
            robot.init(hardwareMap);
            follower = Constants.create(hardwareMap);

            follower.setPose(startPose);
            Path parkPath = Paths.line(startPose, parkPose).constant(startPose);

            while (!isStarted() && !isStopRequested()) {
                follower.setPose(startPose);
                follower.update();
                telemetry.addData("Status", "Ready for START");
                telemetry.addData("Action", "Drive forward 6 inches into park");
                telemetry.update();
            }

            waitForStart();

            if (opModeIsActive()) {
                RobotLogger.log("PARK", "Starting 6-inch forward move");
                telemetry.addData("Status", "Driving forward 6 inches...");
                telemetry.update();

                follower.follow(parkPath);
                while (opModeIsActive() && follower.isBusy()) {
                    follower.update();
                    if (follower.localizer != null && follower.localizer.pose() != null) {
                        Pose p = follower.localizer.pose();
                        telemetry.addData("Live X (in)", "%.2f / 6.00", p.x());
                        telemetry.update();
                    }
                }

                telemetry.addData("Status", "Complete! Parked.");
                telemetry.update();
                RobotLogger.log("PARK", "Finished 6-inch move. Parked successfully.");
                sleep(1000);
            }
        } catch (Throwable t) {
            RobotLogger.error("CRASH", "Exception in SimplePark6InchAuto", t);
            throw t;
        } finally {
            RobotLogger.close();
        }
    }
}
