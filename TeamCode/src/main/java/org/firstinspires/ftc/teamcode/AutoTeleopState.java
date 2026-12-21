package org.firstinspires.ftc.teamcode;

import android.os.Environment;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.util.Properties;

/** Shared field frame: X/Y in mm, CCW robot heading and clockwise turret angle in degrees. */
final class AutoTeleopState {
    static final String FILE_NAME = "auto-v1-state.properties";
    final double xMm, yMm, headingDegrees, turretAngleDegrees;
    final long savedAtMillis;

    AutoTeleopState(double xMm, double yMm, double headingDegrees, double turretAngleDegrees) {
        this(xMm, yMm, headingDegrees, turretAngleDegrees, System.currentTimeMillis());
    }

    AutoTeleopState(double xMm, double yMm, double headingDegrees, double turretAngleDegrees,
                    long savedAtMillis) {
        if (!Double.isFinite(xMm) || !Double.isFinite(yMm)
                || !Double.isFinite(headingDegrees) || !Double.isFinite(turretAngleDegrees)
                || savedAtMillis < 0) {
            throw new IllegalArgumentException("Invalid autonomous position or turret angle");
        }
        this.xMm = xMm;
        this.yMm = yMm;
        this.headingDegrees = headingDegrees;
        // Preserve accumulated travel for V4. V5 restores the equivalent bearing in [0, 360).
        this.turretAngleDegrees = turretAngleDegrees;
        this.savedAtMillis = savedAtMillis;
    }

    private static File[] directories() {
        return new File[] {
                new File(Environment.getExternalStoragePublicDirectory(
                        Environment.DIRECTORY_DOCUMENTS), "FTC"),
                AppUtil.ROBOT_DATA_DIR
        };
    }

    File save() throws IOException {
        return save(directories());
    }

    /** Try Documents first, then the same FTC data directory used by the turret CSV logs. */
    File save(File... directories) throws IOException {
        Properties values = new Properties();
        values.setProperty("version", "1");
        values.setProperty("savedAtMillis", Long.toString(savedAtMillis));
        values.setProperty("xMm", Double.toString(xMm));
        values.setProperty("yMm", Double.toString(yMm));
        values.setProperty("headingDegrees", Double.toString(headingDegrees));
        values.setProperty("turretAngleDegrees", Double.toString(turretAngleDegrees));
        IOException failure = new IOException("Cannot save autonomous state");
        for (File directory : directories) {
            File file = new File(directory, FILE_NAME);
            try {
                if (!directory.isDirectory() && !directory.mkdirs()) {
                    throw new IOException("Cannot create " + directory);
                }
                try (FileOutputStream output = new FileOutputStream(file)) {
                    values.store(output, "Autonomous to TeleOp, mm, CCW heading deg, clockwise turret travel deg");
                    output.getFD().sync();
                }
                return file;
            } catch (IOException | SecurityException e) {
                failure.addSuppressed(e);
            }
        }
        throw failure;
    }

    static Loaded load() throws IOException {
        return load(directories());
    }

    /** A newer fallback file must win over an older file left in Documents. */
    static Loaded load(File... directories) throws IOException {
        Loaded newest = null;
        IOException failure = null;
        for (File directory : directories) {
            File file = new File(directory, FILE_NAME);
            try {
                if (!file.exists()) continue;
                Properties values = new Properties();
                try (FileInputStream input = new FileInputStream(file)) {
                    values.load(input);
                }
                if (!"1".equals(values.getProperty("version"))) {
                    throw new IOException("Unsupported autonomous state version");
                }
                AutoTeleopState state = new AutoTeleopState(
                        number(values, "xMm"), number(values, "yMm"),
                        number(values, "headingDegrees"), number(values, "turretAngleDegrees"),
                        Long.parseLong(values.getProperty("savedAtMillis", "-1")));
                if (newest == null || state.savedAtMillis > newest.state.savedAtMillis) {
                    newest = new Loaded(state, file);
                }
            } catch (IOException | IllegalArgumentException | SecurityException e) {
                failure = new IOException("Cannot load " + file + ": " + e.getMessage(), e);
            }
        }
        if (newest == null && failure != null) throw failure;
        return newest;
    }

    private static double number(Properties values, String key) {
        return Double.parseDouble(values.getProperty(key, "NaN"));
    }

    static final class Loaded {
        final AutoTeleopState state;
        final File file;

        Loaded(AutoTeleopState state, File file) {
            this.state = state;
            this.file = file;
        }
    }
}
