package org.firstinspires.ftc.teamcode.RobotHdw;

import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PathsBlueParkSimple;
import org.firstinspires.ftc.teamcode.pedro.PathsRedParkSimple;
import org.firstinspires.ftc.teamcode.pedro.PathsRedShooting;

/**
 * RedAutonomous (Biobuzz Season Autonomous Program)
 *
 * Executes the Red Alliance autonomous sequence driven by PathsRed:
 * 1. Score preloaded game pieces at start.
 * 2. Move forward, turn toward garden.
 * 3. Drive into garden while running intake & tube wheel to collect game pieces.
 * 4. Move back from garden and return to shooting position.
 * 5. Spin up launcher and score collected pieces.
 * 6. Follow curved path to park.
 */
@Autonomous(name = "Red Alliance Autonomous", group = "Autonomous")
public class BlueAutonomousParkingSimple extends LinearOpMode {

    // Robot hardware and subsystems
    RobotHdw robot = new RobotHdw();
    Follower follower;
    RobotAimSubsystem robotAimSubsystem;
    LauncherSubsystem launcherSubsystem;
    ColorSensorSubsystem colorSensorSubsystem;
    TubeOfDespairSubsystem tubeOfDespairSubsystem;
    IntakeSubsystem intakeSubsystem;
    PathsBlueParkSimple pathsBlueBPS;

    @Override
    public void runOpMode() throws InterruptedException {


        // STEP 1: Set starting robot pose from PathsRed
        follower.setPose(pathsBlueBPS.start);

        telemetry.addData("Status", "Red Autonomous Initialized. Ready for START.");
        telemetry.addData("Start Pose", "X: %.1f, Y: %.1f, Heading: %.1f deg",
                pathsBlueBPS.start.x(), pathsBlueBPS.start.y(), Math.toDegrees(pathsBlueBPS.start.heading()));
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {

            // --- STEP 2: MOVE FORWARD TO SHOOT ---
            telemetry.addData("Auto Phase", "2/6: Moving Forward After Shoot");
            telemetry.update();
            followPathBlocking(pathsBlueBPS.moveFromParkSimpleBLUE());

            // --- STEP 3: SHOOT PRELOAD ---
            telemetry.addData("Auto Phase", "1/6: Shooting Preload");
            telemetry.update();
            followPathBlocking(pathsBlueBPS.moveBackSimpleBLUE());
        }
    }
    /**
     * Follows a Pedro Pathing path until completion while updating odometry.
     */
    private void followPathBlocking(Path path) {
    }
}