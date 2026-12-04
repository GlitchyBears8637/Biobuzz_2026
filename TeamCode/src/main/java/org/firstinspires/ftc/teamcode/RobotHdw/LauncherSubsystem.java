package org.firstinspires.ftc.teamcode.RobotHdw;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * LauncherSubsystem
 * 
 * EDUCATIONAL OVERVIEW FOR ROOKIE PROGRAMMERS:
 * This subsystem manages the game piece shooter mechanism. 
 * 
 * Key concepts:
 * 1. Closed-Loop Velocity Control (PIDF): Using encoder feedback on `DcMotorEx` to maintain 
 *    consistent flywheel RPM under the load of launching game pieces.
 * 2. Vision Distance Scaling: Using the Limelight target area (ta) to dynamically scale 
 *    launcher RPM based on how far away the robot is from the bucket.
 * 3. Tolerance Checking: Ensuring the flywheel has reached target speed before allowing a shot.
 */
public class LauncherSubsystem {

    private final DcMotorEx motorLauncher;
    private final LimelightSubsystem limelight;
    private final RobotAimSubsystem robotAimSubsystem;
    private final Follower follower;

    // --- Tuning Constants ---
    private static final double MIN_TARGET_AREA = 0.23; // Minimum visible target size
    private static final double MAX_TARGET_AREA = 2.5;  // Maximum visible target size
    private static final double MIN_RPM = 1750;
    private static final double MAX_RPM = 2500;
    private static final double TELEOP_MAX_RPM = 2500;
    private static final double RPM_TOLERANCE = 100;    // RPM speed window required before launching
    private static final double TICKS_PER_REVOLUTION = 28; // Encoder resolution for GoBilda / REV motors

    // --- PIDF Coefficients for Velocity Control ---
    // Feedforward (F): Provides baseline voltage for target speed (targetRPM / 6000)
    // Proportional (P): Rapidly corrects speed drops when balls enter the flywheel
    public static double VELO_P = 0.0003; // Corrects ~0.15 power per 500 RPM drop
    public static double VELO_I = 0.0001; // Corrects steady-state offset
    public static double VELO_D = 0.00002;
    public static double VELO_F = 1.0 / 6000.0; // 1.0 power at 6000 RPM

    private final PIDController pidController = new PIDController(VELO_P, VELO_I, VELO_D);

    private double targetRPM = 0;
    private boolean autoshootaim = false;
    private boolean leftBumperWasPressed = false;
    private boolean isTeleOp = false;

    public void setTeleOpMode(boolean teleOp) {
        this.isTeleOp = teleOp;
    }

    public LauncherSubsystem(HardwareMap hardwareMap, LimelightSubsystem limelight, RobotAimSubsystem robotAimSubsystem, Follower follower) {
        this.limelight = limelight;
        this.robotAimSubsystem = robotAimSubsystem;
        this.follower = follower;

        // Initialize shooter motor as a DcMotorEx to utilize advanced velocity PIDF control
        motorLauncher = hardwareMap.get(DcMotorEx.class, "motorLauncher");
        motorLauncher.setDirection(DcMotor.Direction.FORWARD);
        motorLauncher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motorLauncher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /**
     * Called every loop cycle to handle trigger controls (auto-aim/auto-shoot disabled temporarily).
     */
    public void update(Gamepad gamepad, Telemetry telemetry) {
        // Auto-shoot and auto-aim disabled temporarily to prevent follower/pose null errors
        autoshootaim = false;
        
        telemetry.addData("Auto Aim & Shoot", "Disabled");

        // Manual trigger control for shooter RPM
        if (gamepad.right_trigger > 0.1) {
            double normalizedTrigger = (gamepad.right_trigger - 0.1) / 0.9;
            double manualRPM = MIN_RPM + normalizedTrigger * (MAX_RPM - MIN_RPM);
            setRPM(manualRPM);
        } else {
            setRPM(0);
        }
    }

    public void setAutoShootAim(boolean autoAim) {
        this.autoshootaim = autoAim;
    }

    /**
     * Dynamically scales launcher RPM based on camera target size (distance proxy).
     */
    public void aimAndPowerForDistance(double targetArea) {
        double currentMax = isTeleOp ? TELEOP_MAX_RPM : MAX_RPM;
        if (targetArea < MIN_TARGET_AREA || targetArea > MAX_TARGET_AREA) {
            setRPM(0);
            return;
        }

        // Linear interpolation between target area and RPM
        double range = MAX_TARGET_AREA - MIN_TARGET_AREA;
        double fraction = (targetArea - MIN_TARGET_AREA) / range;
        double rpm = currentMax + fraction * (MIN_RPM - currentMax);
        double clampedRpm = Math.max(MIN_RPM, Math.min(rpm, currentMax));

        setRPM(clampedRpm);
    }

    public void aimAndPowerFromPose() {
        Pose robotPose = follower.closestPose();
        double targetX = limelight.getAlliance() == LimelightSubsystem.Alliance.RED ? 127 : 16;
        double targetY = 131;
        double dx = targetX - robotPose.x();
        double dy = targetY - robotPose.y();
        double distance = Math.sqrt(dx * dx + dy * dy);

        final double MIN_DISTANCE = 50.0;
        final double MAX_DISTANCE = 150.0;

        if (distance < MIN_DISTANCE || distance > MAX_DISTANCE) {
            setRPM(0);
            return;
        }
        double currentMax = isTeleOp ? TELEOP_MAX_RPM : MAX_RPM;
        double range = MAX_DISTANCE - MIN_DISTANCE;
        double fraction = (distance - MIN_DISTANCE) / range;

        double rpm = MIN_RPM + fraction * (currentMax - MIN_RPM);
        double clampedRpm = Math.max(MIN_RPM, Math.min(rpm, currentMax));

        setRPM(clampedRpm);
    }

    /**
     * Sets the target RPM and updates the closed-loop PIDF controller.
     */
    public void setRPM(double rpm) {
        this.targetRPM = rpm;
        pidController.setTarget(rpm);
        updatePIDF();
    }

    /**
     * Updates PIDF velocity calculation and sets motor power.
     */
    public void updatePIDF() {
        if (targetRPM <= 0) {
            motorLauncher.setPower(0);
            pidController.reset();
            return;
        }

        double currentRPM = getRPM();
        // Feedforward sets the baseline power for target RPM (e.g., 3000 / 6000 = 0.50)
        double feedforward = targetRPM * VELO_F;
        // PID corrects for drag, battery sag, and speed drop when launching balls
        double pidOutput = pidController.update(currentRPM);
        double totalPower = Math.min(1.0, Math.max(0.0, feedforward + pidOutput));

        // Negate power to match physical launch direction
        motorLauncher.setPower(-totalPower);
    }

    public double getRPM() {
        return (Math.abs(motorLauncher.getVelocity()) * 60.0) / TICKS_PER_REVOLUTION;
    }

    public double getTargetRPM() {
        return targetRPM;
    }

    /**
     * Returns true when the flywheel has reached target speed within tolerance (safe to shoot).
     */
    public boolean isRpmWithinTolerance() {
        return Math.abs(getRPM() - targetRPM) < RPM_TOLERANCE && targetRPM != 0;
    }

    public boolean isAutoShootAim() {
        return autoshootaim;
    }
}
