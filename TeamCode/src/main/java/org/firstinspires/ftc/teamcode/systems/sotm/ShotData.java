package org.firstinspires.ftc.teamcode.systems.sotm;

import com.acmerobotics.dashboard.config.Config;

import java.io.BufferedReader;
import java.io.FileReader;
import java.io.IOException;

/**
 * Shot data table for the SOTM system.
 * Distance in inches, flywheel velocity in ticks/s, time of flight in seconds.
 * Hood is fixed at Shooter.HOOD_DEG (70 deg).
 * 
 * REAL ROBOT: HD Hex motor with 4:1 internal + 4:3 external to 600g flywheel.
 * Encoder on motor shaft: 28 CPR * 4 (internal) = 112 CPR at motor output.
 * Max motor output: 750 RPM -> 750/60 * 112 = 1400 ticks/sec.
 * Flywheel: 4:3 reduction -> 562.5 RPM flywheel.
 * 
 * These values are for REAL ROBOT. Simulator values will differ.
 * Use the SOTMTeleOp to collect real robot data and update this table.
 */
@Config
public class ShotData {
    private ShotData() {}

    /** distance (in), flywheel velocity in ticks/s, time of flight (s).
     *  Hood is fixed at Shooter.HOOD_DEG (70 deg).
     *  Velocities in REAL motor encoder ticks/s (112 CPR at motor output).
     *  Max velocity ~1400 ticks/sec (750 RPM motor output).
     */
    public static void load(ShotTable table) {
        // REAL ROBOT values (velocity in motor encoder ticks/s, tof in seconds)
        // These are PLACEHOLDER estimates - MUST be tuned on real robot!
        // Format: distance (in), velocity (ticks/s), time of flight (s)
        table.add(92.3, 1350, 1.15);   // Long range ~92in
        table.add(82.0, 1280, 1.05);
        table.add(72.0, 1200, 0.95);
        table.add(62.0, 1120, 0.85);
        table.add(55.0, 1050, 0.75);
        table.add(48.0,  980, 0.65);
        table.add(43.7,  930, 0.55);   // Close range ~44in
    }

    /**
     * Load shot table from a file on the robot controller.
     * File format: distance,velocity,tof (one per line)
     * Example: 92.3,1350,1.15
     */
    public static void loadFromFile(ShotTable table, String filename) {
        try {
            java.io.File file = new java.io.File(filename);
            if (!file.exists()) {
                // Try relative to current working directory
                file = new java.io.File(System.getProperty("user.dir"), filename);
            }
            if (!file.exists()) return;
            
            try (BufferedReader reader = new BufferedReader(new FileReader(file))) {
                String line;
                while ((line = reader.readLine()) != null) {
                    line = line.trim();
                    if (line.isEmpty() || line.startsWith("#")) continue;
                    String[] parts = line.split(",");
                    if (parts.length >= 3) {
                        double dist = Double.parseDouble(parts[0].trim());
                        double vel = Double.parseDouble(parts[1].trim());
                        double tof = Double.parseDouble(parts[2].trim());
                        table.add(dist, vel, tof);
                    }
                }
            }
        } catch (IOException e) {
            System.err.println("Failed to load shot table from " + filename + ": " + e.getMessage());
        }
    }
}
