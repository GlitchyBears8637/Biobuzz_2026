package org.firstinspires.ftc.teamcode.RobotHdw;

import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PathsBlueParkExpanded;

/**
 * BlueAutonomousParkingExpanded
 *
 * Executes the Blue Alliance park expanded sequence:
 * 1. Park in Blue expanded parking zone.
 */
@Autonomous(name = "Blue Auto: Park Expanded", group = "Autonomous")
public class BlueAutonomousParkingExpanded extends LinearOpMode {

    // Robot hardware and subsystems
    RobotHdw robot = new RobotHdw();
    Follower follower;
    PathsBlueParkExpanded pathsBlueBPE;

    @Override
    public void runOpMode() throws InterruptedException {
        // STEP 1: Initialize hardware, Pedro Follower, and Paths
        robot.init(hardwareMap);
        follower = Constants.create(hardwareMap);
        pathsBlueBPE = new PathsBlueParkExpanded();

        follower.setPose(pathsBlueBPE.start);

        while (!isStarted() && !isStopRequested()) {
            follower.setPose(pathsBlueBPE.start);
            follower.update();
            telemetry.addData("Status", "Blue Auto: Park Expanded Initialized. Ready for START.");
            telemetry.addData("Start Pose", "X: %.1f, Y: %.1f, Heading: %.1f deg",
                    pathsBlueBPE.start.x(), pathsBlueBPE.start.y(), Math.toDegrees(pathsBlueBPE.start.heading()));
            telemetry.update();
        }

        waitForStart();

        if (opModeIsActive()) {

            // --- STEP 2: PARK OTHER ---
            telemetry.addData("Auto Phase", "1/1: Parking Other");
            telemetry.update();
            followPathBlocking(pathsBlueBPE.parkOtherBLUE());

            telemetry.addData("Auto Phase", "Complete! Parked.");
            telemetry.update();
        }
    }

    /**
     * Follows a Pedro Pathing path until completion while updating odometry.
     */
    private void followPathBlocking(Path path) {
        follower.follow(path);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
        }
    }
}
