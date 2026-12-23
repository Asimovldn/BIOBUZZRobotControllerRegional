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
 * These values are tuned for the simulator. Real robot values will differ.
 * Use the SOTMTeleOp to collect real robot data and update this table.
 */
@Config
public class ShotData {
    private ShotData() {}

    /** distance (in), flywheel ticks/s, time of flight (s). The hood is fixed, see Shooter.HOOD_DEG. */
    public static void load(ShotTable table) {
        // Simulator-tuned values (velocity in ticks/s, tof in seconds)
        // Velocities include the +530/+550 offset from the original code
        table.add(92.3, 1800, 1.2);    // Long range
        table.add(82,   1770, 1.2);
        table.add(71.4, 1720, 1.0);
        table.add(69,   1700, 1.0);
        table.add(60,   1680, 0.8);
        table.add(55,   1675, 0.65);
        table.add(43.7, 1625, 0.3);    // Close range
    }

    /**
     * Load shot table from a file on the robot controller.
     * File format: distance,velocity,tof (one per line)
     * Example: 92.3,1800,1.2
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
