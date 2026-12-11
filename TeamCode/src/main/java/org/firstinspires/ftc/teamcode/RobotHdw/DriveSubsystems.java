package org.firstinspires.ftc.teamcode.RobotHdw;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * DriveSubsystems
 *
 * EDUCATIONAL OVERVIEW FOR ROOKIE PROGRAMMERS:
 * This subsystem handles driver-controlled (TeleOp) movement of the robot using Pedro Pathing.
 *
 * Key concepts:
 * 1. Mecanum Drive Kinematics: Allows omnidirectional movement (moving forward/backward,
 *    strafing left/right, and rotating in place simultaneously).
 * 2. Gamepad Inputs:
 *    - Left Stick Y: Controls forward / reverse driving.
 *    - Left Stick X: Controls strafing (sliding left / right).
 *    - Right Stick X: Controls turning (rotation).
 */
public class DriveSubsystems {

    private final Follower follower;

    // --- Speed Scaling Multipliers ---
    public static double DEFAULT_SPEED = 0.40; // 40% speed for precision maneuvering
    public static double TURBO_SPEED   = 1.00; // 100% full speed when holding Right Bumper

    /**
     * Constructor: Connects the drive subsystem to the Pedro Pathing Follower instance.
     */
    public DriveSubsystems(Follower follower) {
        this.follower = follower;
    }

    /**
     * Called every loop cycle in TeleOp to read gamepad joysticks and drive the robot.
     * Holding Right Bumper (RB) engages 100% Turbo speed; otherwise limits to 40%.
     */
    public void loop(Gamepad gamepad) {
        if (follower == null || gamepad == null) return;

        double speedScale = gamepad.right_bumper ? TURBO_SPEED : DEFAULT_SPEED;

        // Feed driver joystick values into Pedro Pathing's manual drive function with speed scaling
        follower.manual(
                gamepad.left_stick_y * speedScale,    // Forward / Reverse
                -gamepad.left_stick_x * speedScale,   // Strafe Left / Right (inverted)
                gamepad.right_stick_x * speedScale    // Turn Left / Right
        );

        // Update the follower's internal position and motor outputs
        follower.update();
    }
}
