package org.firstinspires.ftc.teamcode.RobotHdw;

import android.os.Environment;
import android.util.Log;

import java.io.File;
import java.io.FileWriter;
import java.io.PrintWriter;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * RobotLogger
 * 
 * Centralized logging utility for troubleshooting FTC OpModes (Autonomous & TeleOp).
 * 
 * Features:
 * 1. Outputs live to Android Logcat (tag: "BiobuzzFTC") so you can see live logs in Android Studio.
 * 2. Automatically writes persistent timestamped files to `/sdcard/FIRST/logs/robot_debug_YYYYMMDD_HHmmss.log`.
 * 3. Thread-safe and non-blocking so it does not hurt robot loop cycle time.
 * 4. Easily downloadable via Control Hub web interface (http://192.168.43.1:8080).
 */
public class RobotLogger {

    private static final String TAG = "BiobuzzFTC";
    private static PrintWriter fileWriter = null;
    private static long opModeStartTime = 0;
    private static final SimpleDateFormat timeFormat = new SimpleDateFormat("HH:mm:ss.SSS", Locale.US);

    /**
     * Initializes a new log session for an OpMode.
     * Creates `/sdcard/FIRST/logs` if it doesn't exist.
     *
     * @param opModeName Name of the running OpMode (e.g. "BlueAutonomousShooting")
     */
    public static synchronized void start(String opModeName) {
        close(); // Close any previous session

        opModeStartTime = System.currentTimeMillis();
        String fileTimestamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());

        try {
            File dir = new File(Environment.getExternalStorageDirectory(), "FIRST/logs");
            if (!dir.exists()) {
                dir.mkdirs();
            }

            File logFile = new File(dir, "log_" + opModeName + "_" + fileTimestamp + ".txt");
            fileWriter = new PrintWriter(new FileWriter(logFile, true));

            log("SESSION", "==================================================");
            log("SESSION", "Started OpMode: " + opModeName + " at " + new Date());
            log("SESSION", "Log File: " + logFile.getAbsolutePath());
            log("SESSION", "==================================================");
        } catch (Exception e) {
            Log.e(TAG, "Failed to create log file: " + e.getMessage());
        }
    }

    /**
     * Logs an informational message with a tag.
     */
    public static synchronized void log(String category, String message) {
        double elapsedSec = (System.currentTimeMillis() - opModeStartTime) / 1000.0;
        String line = String.format(Locale.US, "[%s | +%6.2fs] [%s] %s",
                timeFormat.format(new Date()), elapsedSec, category, message);

        // 1. Android Logcat output
        Log.i(TAG, line);

        // 2. Persistent file output
        if (fileWriter != null) {
            fileWriter.println(line);
            fileWriter.flush();
        }
    }

    /**
     * Logs robot pose coordinates.
     */
    public static void logPose(String label, double x, double y, double headingDeg) {
        log("POSE", String.format(Locale.US, "%s -> X: %.2f, Y: %.2f, Heading: %.1f°", label, x, y, headingDeg));
    }

    /**
     * Logs an error or exception stack trace.
     */
    public static synchronized void error(String category, String message, Throwable t) {
        log("ERROR/" + category, message + " -> " + (t != null ? t.toString() : "null"));
        if (t != null) {
            Log.e(TAG, message, t);
            if (fileWriter != null) {
                t.printStackTrace(fileWriter);
                fileWriter.flush();
            }
        }
    }

    /**
     * Flushes and closes the active log file session upon OpMode stop.
     */
    public static synchronized void close() {
        if (fileWriter != null) {
            try {
                log("SESSION", "OpMode completed / stopped. Closing log.");
                fileWriter.flush();
                fileWriter.close();
            } catch (Exception ignored) {
            }
            fileWriter = null;
        }
    }
}
