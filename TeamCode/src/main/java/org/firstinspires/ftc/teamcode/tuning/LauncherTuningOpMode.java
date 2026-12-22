package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.RobotHdw.PIDController;
import org.firstinspires.ftc.teamcode.RobotHdw.TubeOfDespairSubsystem;

/**
 * LauncherTuningOpMode
 * 
 * Standalone OpMode to test and calibrate launcher flywheel speeds,
 * index the Tube of Despair, and run the intake to feed and test shots.
 * 
 * Controls:
 * - Dpad Up: Increase target RPM (+50 RPM)
 * - Dpad Down: Decrease target RPM (-50 RPM)
 * - Dpad Right: Fine increase (+10 RPM)
 * - Dpad Left: Fine decrease (-10 RPM)
 * - Y button: Jump to preset high (3400 RPM)
 * - X button: Jump to preset mid (3000 RPM)
 * - A button: Jump to preset low (2750 RPM)
 * - B button: Stop launcher (0 RPM)
 * - Right Bumper: Toggle launcher motor ON / OFF at current target RPM
 * 
 * Tube of Despair & Intake Controls:
 * - Right Trigger (> 0.5): Step Tube of Despair forward (1 to 8, then rewinds)
 * - Left Trigger (> 0.5): Rewind Tube of Despair back to home (0.00)
 * - Left Bumper: Toggle Intake ON / OFF
 */
@TeleOp(name = "Tuning: Launcher Speed", group = "Tuning")
public class LauncherTuningOpMode extends LinearOpMode {

    private static final double TICKS_PER_REVOLUTION = 28.0; // Standard REV / GoBilda HD Hex
    private static final double RPM_TOLERANCE = 100.0;

    // --- Software PIDF Controller for Launcher Velocity ---
    // Feedforward (F): Baseline power proportional to target RPM (targetRPM / 6000)
    // Proportional (P): Quickly corrects speed drops when loading balls
    // Integral (I): Eliminates steady-state offset
    public static double VELO_P = 0.0003;
    public static double VELO_I = 0.0001;
    public static double VELO_D = 0.00002;
    public static double VELO_F = 1.0 / 6000.0; // 6000 RPM bare motor free speed

    private final PIDController pidController = new PIDController(VELO_P, VELO_I, VELO_D);

    private double targetRPM = 2250.0; // Default to Yellow ball target speed
    private boolean motorRunning = false;
    private int tubeStepCount = 3; // Starts fully preloaded at Step 3 (0.196) so RT launches Step 4
    private boolean intakeRunning = false;

    // Edge detection flags for button / trigger presses
    private boolean dpadUpWasPressed = false;
    private boolean dpadDownWasPressed = false;
    private boolean dpadRightWasPressed = false;
    private boolean dpadLeftWasPressed = false;
    private boolean rightBumperWasPressed = false;
    private boolean leftBumperWasPressed = false;
    private boolean rightTriggerWasPressed = false;
    private boolean leftTriggerWasPressed = false;
    private boolean aWasPressed = false;
    private boolean bWasPressed = false;
    private boolean xWasPressed = false;
    private boolean yWasPressed = false;

    private static double getStepPosition(int step) {
        return TubeOfDespairSubsystem.getStepPosition(step);
    }

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry.addData("Status", "Initializing launcher, intake, and tube servo...");
        telemetry.update();

        DcMotorEx motorLauncher = hardwareMap.get(DcMotorEx.class, "motorLauncher");
        motorLauncher.setDirection(DcMotor.Direction.FORWARD);
        motorLauncher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // FLOAT allows smooth flywheel coasting
        motorLauncher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // Open loop power control while reading encoder velocity

        // Hardware devices for feed testing
        DcMotor motorIntake = null;
        try {
            motorIntake = hardwareMap.get(DcMotor.class, "motorIntake");
            motorIntake.setDirection(DcMotor.Direction.FORWARD);
            motorIntake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        } catch (Exception e) {
            telemetry.addData("Warning", "motorIntake not found in config");
        }

        Servo servoTubeWheel = null;
        try {
            servoTubeWheel = hardwareMap.get(Servo.class, "servoTubeWheel");
            servoTubeWheel.setPosition(TubeOfDespairSubsystem.getStepPosition(3)); // Primed fully preloaded at Step 3
        } catch (Exception e) {
            telemetry.addData("Warning", "servoTubeWheel not found in config");
        }

        telemetry.addData("Status", "Ready. Press START to test and tune launcher.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // --- Target RPM Adjustments ---
            // Coarse adjustments (+/- 50 RPM)
            if (gamepad1.dpad_up && !dpadUpWasPressed) {
                targetRPM = Math.min(4000, targetRPM + 50);
            }
            if (gamepad1.dpad_down && !dpadDownWasPressed) {
                targetRPM = Math.max(0, targetRPM - 50);
            }

            // Fine adjustments (+/- 10 RPM)
            if (gamepad1.dpad_right && !dpadRightWasPressed) {
                targetRPM = Math.min(4000, targetRPM + 10);
            }
            if (gamepad1.dpad_left && !dpadLeftWasPressed) {
                targetRPM = Math.max(0, targetRPM - 10);
            }

            // Presets
            if (gamepad1.y && !yWasPressed) targetRPM = 3400;
            if (gamepad1.x && !xWasPressed) targetRPM = 3000;
            if (gamepad1.a && !aWasPressed) targetRPM = 2750;

            // Stop immediately
            if (gamepad1.b && !bWasPressed) {
                motorRunning = false;
            }

            // Toggle launcher motor running state
            if (gamepad1.right_bumper && !rightBumperWasPressed) {
                motorRunning = !motorRunning;
            }

            // --- Intake Toggle (Left Bumper) ---
            if (gamepad1.left_bumper && !leftBumperWasPressed) {
                intakeRunning = !intakeRunning;
            }
            if (motorIntake != null) {
                motorIntake.setPower(intakeRunning ? 0.5 : 0.0);
            }

            // --- Tube of Despair Indexing (Right Trigger) & Rewind (Left Trigger) ---
            boolean rightTriggerPressed = gamepad1.right_trigger > 0.5;
            boolean leftTriggerPressed = gamepad1.left_trigger > 0.5;

            if (rightTriggerPressed && !rightTriggerWasPressed) {
                tubeStepCount++;
                if (tubeStepCount > 7) {
                    tubeStepCount = 3; // Rewind back to fully preloaded state (Step 3)
                }
                if (servoTubeWheel != null) {
                    servoTubeWheel.setPosition(getStepPosition(tubeStepCount));
                }
            }

            if (leftTriggerPressed && !leftTriggerWasPressed) {
                tubeStepCount = 3; // Reset to fully preloaded state
                if (servoTubeWheel != null) {
                    servoTubeWheel.setPosition(TubeOfDespairSubsystem.getStepPosition(3));
                }
            }

            // Update edge detection states
            dpadUpWasPressed = gamepad1.dpad_up;
            dpadDownWasPressed = gamepad1.dpad_down;
            dpadRightWasPressed = gamepad1.dpad_right;
            dpadLeftWasPressed = gamepad1.dpad_left;
            rightBumperWasPressed = gamepad1.right_bumper;
            leftBumperWasPressed = gamepad1.left_bumper;
            rightTriggerWasPressed = rightTriggerPressed;
            leftTriggerWasPressed = leftTriggerPressed;
            aWasPressed = gamepad1.a;
            bWasPressed = gamepad1.b;
            xWasPressed = gamepad1.x;
            yWasPressed = gamepad1.y;

            // --- Closed-Loop PIDF Velocity Control ---
            double rawVelocity = motorLauncher.getVelocity();
            double currentRPM = (Math.abs(rawVelocity) * 60.0) / TICKS_PER_REVOLUTION;
            double effectiveTarget = motorRunning ? targetRPM : 0.0;

            double targetPower = 0.0;
            if (motorRunning && targetRPM > 0) {
                pidController.setTarget(targetRPM);
                // Feedforward gives the baseline power for target RPM (e.g. 3000 / 6000 = 0.50)
                double feedforward = targetRPM * VELO_F;
                // PID calculates corrections based on actual vs target RPM
                double pidCorrection = pidController.update(currentRPM);
                targetPower = Math.min(1.0, Math.max(0.0, feedforward + pidCorrection));
            } else {
                pidController.reset();
            }

            // Command motor with negated power to match launch rotation direction
            motorLauncher.setPower(-targetPower);

            double rpmError = currentRPM - effectiveTarget;
            boolean atSpeed = motorRunning && Math.abs(rpmError) <= RPM_TOLERANCE;

            // --- Telemetry ---
            telemetry.addData("=== LAUNCHER PIDF ===", motorRunning ? "RUNNING" : "STOPPED");
            telemetry.addData("Launcher State", motorRunning ? "[ON] (RB)" : "[OFF] (RB)");
            telemetry.addData("Target RPM", "%.0f", targetRPM);
            telemetry.addData("Current RPM", "%.1f (Raw: %.0f ticks/sec)", currentRPM, rawVelocity);
            telemetry.addData("PIDF Motor Power", "%.1f%% (Power: %.3f)", targetPower * 100.0, motorLauncher.getPower());
            telemetry.addData("RPM Error", "%.1f", rpmError);
            telemetry.addData("Ready to Shoot?", atSpeed ? "YES" : "NO");
            telemetry.addLine();
            telemetry.addData("=== TUBE & INTAKE ===", "");
            telemetry.addData("Tube Step", "%d / 8 (Pos: %.2f)", tubeStepCount, getStepPosition(tubeStepCount));
            telemetry.addData("Intake", intakeRunning ? "[ON 50%%] (LB)" : "[OFF] (LB)");
            telemetry.addLine();
            telemetry.addLine("Controls:");
            telemetry.addLine("  RB           : Toggle Launcher ON/OFF");
            telemetry.addLine("  LB           : Toggle Intake ON/OFF");
            telemetry.addLine("  Right Trigger: Index Tube (+1 step)");
            telemetry.addLine("  Left Trigger : Rewind Tube (0.00)");
            telemetry.addLine("  Dpad Up/Down : +/- 50 RPM");
            telemetry.addLine("  Dpad Left/Rt : +/- 10 RPM");
            telemetry.addLine("  Y / X / A    : 3400 / 3000 / 2750 RPM");
            telemetry.addLine("  B            : Stop Launcher");
            telemetry.update();
        }

        motorLauncher.setVelocity(0);
        motorLauncher.setPower(0);
        if (motorIntake != null) motorIntake.setPower(0);
    }
}
