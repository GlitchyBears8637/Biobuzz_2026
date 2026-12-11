package org.firstinspires.ftc.teamcode.RobotHdw;

import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PathsBlueShooting;

/**
 * RedAutonomous (Biobuzz Season Autonomous Program)
 *
 * Executes the Red Alliance autonomous sequence driven by Pathsblue:
 * 1. Score preloaded game pieces at start.
 * 2. Move forward, turn toward garden.
 * 3. Drive into garden while running intake & tube wheel to collect game pieces.
 * 4. Move back from garden and return to shooting position.
 * 5. Spin up launcher and score collected pieces.
 * 6. Follow curved path to park.
 */
@Autonomous(name = "Blue Auto: Shooting", group = "Autonomous")
public class BlueAutonomousShooting extends LinearOpMode {

    // Robot hardware and subsystems
    RobotHdw robot = new RobotHdw();
    Follower follower;
    RobotAimSubsystem robotAimSubsystem;
    LauncherSubsystem launcherSubsystem;
    ColorSensorSubsystem colorSensorSubsystem;
    TubeOfDespairSubsystem tubeOfDespairSubsystem;
    IntakeSubsystem intakeSubsystem;
    CornerGuideSubsystem cornerGuideSubsystem;
    PathsBlueShooting pathsBlueS;

    @Override
    public void runOpMode() throws InterruptedException {

        // --- STEP 1: INITIALIZATION PHASE ---
        robot.init(hardwareMap);
        follower = Constants.create(hardwareMap);
        pathsBlueS = new PathsBlueShooting();

        robotAimSubsystem = new RobotAimSubsystem(robot, null);
        launcherSubsystem = new LauncherSubsystem(hardwareMap, null, robotAimSubsystem, follower);
        colorSensorSubsystem = new ColorSensorSubsystem(robot);
        tubeOfDespairSubsystem = new TubeOfDespairSubsystem(robot, launcherSubsystem, colorSensorSubsystem);
        intakeSubsystem = new IntakeSubsystem(robot);
        cornerGuideSubsystem = new CornerGuideSubsystem(robot);

        // Set starting robot pose from Pathsblue
        follower.setPose(pathsBlueS.start);

        telemetry.addData("Status", "Red Autonomous Initialized. Ready for START.");
        telemetry.addData("Start Pose", "X: %.1f, Y: %.1f, Heading: %.1f deg",
                pathsBlueS.start.x(), pathsBlueS.start.y(), Math.toDegrees(pathsBlueS.start.heading()));
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {

            // --- STEP 2: SHOOT PRELOAD ---
            telemetry.addData("Auto Phase", "1/6: Shooting Preload");
            telemetry.update();

            shootGamePieces(LauncherSubsystem.BallTargetSpeed.BLUE_RED, 2.5); // Preload is blue/red (3100 RPM)

            // --- STEP 3: MOVE FORWARD AFTER SHOOT ---
            telemetry.addData("Auto Phase", "2/6: Moving Forward After Shoot");
            telemetry.update();
            followPathBlocking(pathsBlueS.moveForwardToShootBLUE());

            // --- STEP 4: TURN TOWARD GARDEN ---
            telemetry.addData("Auto Phase", "3/6: Turn Toward Garden");
            telemetry.update();
            followPathBlocking(pathsBlueS.moveTowardsGardenBLUE());

            // --- STEP 5: INTAKE GARDEN BALLS ---
            telemetry.addData("Auto Phase", "4/6: Collecting Garden Balls");
            telemetry.update();

            // Deploy corner guides and turn intake motor on
            cornerGuideSubsystem.deploy();
            intakeSubsystem.turnOn();

            followPathBlocking(pathsBlueS.collectFromGardenBLUE());

            // --- STEP 6: RETURN TO SHOOTING POSITION ---
            telemetry.addData("Auto Phase", "5/6: Returning To Shoot");
            telemetry.update();

            followPathBlocking(pathsBlueS.moveToSecondShootBLUE());

            // Retract corner guides and stop intake once leaving collection zone
            cornerGuideSubsystem.retract();
            intakeSubsystem.turnOff();

            // Score collected game pieces (from garden: Yellow or Blue balls)
            shootGamePieces(LauncherSubsystem.BallTargetSpeed.YELLOW, 3.0);

            // --- STEP 7: PARK ---
            telemetry.addData("Auto Phase", "6/6: Parking");
            telemetry.update();
            followPathBlocking(pathsBlueS.parkAfterShootBLUE());

            telemetry.addData("Auto Phase", "Complete! Parked.");
            telemetry.update();
        }
    }

    /**
     * Follows a Pedro Pathing path until completion while updating odometry.
     */
    private void followPathBlocking(Path path) {
        follower.follow(path);
        while (opModeIsActive() && !follower.atParametricEnd()) {
            follower.update();
        }
    }

    /**
     * Overloaded helper allowing BallTargetSpeed enum (YELLOW = 2250, BLUE_RED = 3100).
     */
    private void shootGamePieces(LauncherSubsystem.BallTargetSpeed speed, double durationSeconds) {
        shootGamePieces(speed.rpm, durationSeconds);
    }

    /**
     * Spins up the flywheel and indexes the tube pockets to launch game pieces.
     */
    private void shootGamePieces(double targetRpm, double durationSeconds) {
        launcherSubsystem.setRPM(targetRpm);
        ElapsedTime timer = new ElapsedTime();

        // Wait up to 1.5s for flywheel to reach target speed
        while (opModeIsActive() && timer.seconds() < 1.5 && !launcherSubsystem.isRpmWithinTolerance()) {
            follower.update();
        }

        // Cycle through pockets to feed balls into launcher
        ElapsedTime shootTimer = new ElapsedTime();
        double stepInterval = durationSeconds / 4.0;
        int step = 0;
        while (opModeIsActive() && shootTimer.seconds() < durationSeconds) {
            int currentStep = (int) (shootTimer.seconds() / stepInterval);
            if (currentStep > step) {
                tubeOfDespairSubsystem.nextPocket();
                step = currentStep;
            }
            follower.update();
        }

        // Stop launcher and rewind tube
        tubeOfDespairSubsystem.rewind();
        launcherSubsystem.setRPM(0);
    }
}
