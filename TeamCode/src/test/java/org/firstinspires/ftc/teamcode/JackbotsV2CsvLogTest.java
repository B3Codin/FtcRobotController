package org.firstinspires.ftc.teamcode;

import java.io.File;
import java.io.IOException;
import java.io.StringWriter;
import java.io.Writer;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/** Standalone tests of the actual automatic CSV writer; no robot hardware required. */
public final class JackbotsV2CsvLogTest {
    private static int checks;

    private static void expect(boolean value, String message) {
        checks++;
        if (!value) throw new AssertionError(message);
    }

    private static Object[] details() {
        Object[] values = new Object[53];
        Arrays.fill(values, 0.0);
        values[0] = "ACTIVE";
        values[6] = 1433.0;
        values[7] = -1494.0;
        values[9] = true;
        values[13] = true;
        values[14] = true;
        values[15] = 44.85;
        values[16] = 60.5;
        values[18] = 0.2;
        values[19] = true;
        values[20] = true;
        values[21] = "READY";
        values[22] = false;
        values[23] = false;
        values[26] = false;
        values[27] = false;
        values[38] = 12.5;
        values[39] = "APPROACH";
        values[40] = 0.2;
        values[41] = 0.06;
        values[42] = 0.10;
        values[43] = true;
        values[44] = -0.5;
        values[45] = true;
        values[46] = 12.08;
        values[47] = -888.0;
        values[48] = -1720.0;
        values[49] = -900.0;
        values[50] = -1750.0;
        values[51] = 0.026;
        values[52] = true;
        return values;
    }

    private static List<List<String>> parse(String csv) {
        List<List<String>> rows = new ArrayList<>();
        List<String> row = new ArrayList<>();
        StringBuilder cell = new StringBuilder();
        boolean quoted = false;
        for (int i = 0; i < csv.length(); i++) {
            char c = csv.charAt(i);
            if (c == '"') {
                if (quoted && i + 1 < csv.length() && csv.charAt(i + 1) == '"') {
                    cell.append('"');
                    i++;
                } else quoted = !quoted;
            } else if (!quoted && (c == ',' || c == '\n')) {
                row.add(cell.toString());
                cell.setLength(0);
                if (c == '\n') { rows.add(row); row = new ArrayList<>(); }
            } else cell.append(c);
        }
        expect(!quoted && row.isEmpty() && cell.length() == 0, "CSV ends with a complete record");
        return rows;
    }

    private static final class CountingWriter extends StringWriter {
        int flushes;
        boolean closed;
        @Override public void flush() { flushes++; }
        @Override public void close() { closed = true; }
    }

    public static void main(String[] args) throws Exception {
        CountingWriter sink = new CountingWriter();
        JackbotsTeleOpv2.CsvLog log = new JackbotsTeleOpv2.CsvLog(sink);
        Object[] values = details();
        log.record(0, "START", "Tracking", true, values);
        int flushedAtStart = sink.flushes;
        log.record(0.01, "SAMPLE", "Tracking", false, values);
        expect(parse(sink.toString()).size() == 2, "Unchanged samples inside 50 ms are skipped");
        log.record(0.06, "SAMPLE", "Tracking", false, values);
        expect(sink.flushes == flushedAtStart, "Normal samples are buffered");
        log.record(0.07, "SAMPLE", "FAULT: direction, check \"encoder\"\nsecond line", false, values);
        expect(sink.flushes > flushedAtStart, "State changes are immediately flushed");
        List<List<String>> rows = parse(sink.toString());
        expect(rows.get(3).get(3).equals("FAULT: direction, check \"encoder\"\nsecond line"),
                "Commas, quotes and line breaks round-trip in CSV");
        for (List<String> row : rows) expect(row.size() == 57, "Header and data columns match");
        expect(rows.get(0).subList(50, 57).equals(Arrays.asList("battery_voltage_v", "fly_front_rpm", "fly_back_rpm",
                "fly_front_target_rpm", "fly_back_target_rpm", "shooter_sample_age_s", "flywheels_ready")),
                "Headers identify measured values, commands, sample age, and readiness");
        expect(rows.get(1).subList(50, 57).equals(Arrays.asList("12.08", "-888.0", "-1720.0",
                "-900.0", "-1750.0", "0.026", "true")), "Voltage, signed RPM, and readiness survive CSV parsing");
        expect(rows.get(1).subList(47, 50).equals(Arrays.asList("true", "-0.5", "true")),
                "Flywheels, roller power, and blocker command map to the documented columns");
        expect(rows.get(1).get(42).equals("12.5") && rows.get(1).get(43).equals("APPROACH"),
                "Velocity and motion phase are logged for smoothing diagnostics");
        expect(rows.get(1).get(10).equals("1433.0") && rows.get(1).get(11).equals("-1494.0"),
                "Goal coordinates map to the documented columns");

        int beforeEdge = rows.size();
        values[24] = 0.5;
        log.record(0.071, "SAMPLE", "FAULT: direction, check \"encoder\"\nsecond line", false, values);
        expect(parse(sink.toString()).size() == beforeEdge + 1, "Short trigger press is captured immediately");
        values[24] = 0.6;
        log.record(0.072, "SAMPLE", "FAULT: direction, check \"encoder\"\nsecond line", false, values);
        expect(parse(sink.toString()).size() == beforeEdge + 1, "Analog noise above threshold does not force a flush");
        values[24] = 0.0;
        log.record(0.073, "SAMPLE", "FAULT: direction, check \"encoder\"\nsecond line", false, values);
        expect(parse(sink.toString()).size() == beforeEdge + 2, "Trigger release is captured");
        values[26] = true;
        log.record(0.074, "SAMPLE", "FAULT: direction, check \"encoder\"\nsecond line", false, values);
        expect(parse(sink.toString()).size() == beforeEdge + 3, "D-pad toggle edge is captured");

        int oldFlushes = sink.flushes;
        log.record(1.2, "SAMPLE", "FAULT: direction, check \"encoder\"\nsecond line", false, values);
        expect(sink.flushes == oldFlushes + 1, "Buffered samples flush at least each second");
        values[9] = false;
        values[22] = true;
        values[23] = true;
        log.record(1.201, "ENCODER_READ_FAILED", "Tracking", true, values);
        values[18] = 0.0;
        values[0] = "STOPPED";
        log.record(1.202, "STOP", "Tracking", true, values);
        log.close();
        expect(sink.closed, "STOP closes the output");
        rows = parse(sink.toString());
        List<String> failed = rows.get(rows.size() - 2);
        expect(failed.get(13).equals("false") && failed.get(26).equals("true") && failed.get(27).equals("true"),
                "Failed encoder sample preserves STOP and interrupt context");
        expect(rows.get(rows.size() - 1).get(22).equals("0.0"), "STOP row records zero commanded power");

        CountingWriter trackingSink = new CountingWriter();
        JackbotsTeleOpv2.CsvLog trackingLog = new JackbotsTeleOpv2.CsvLog(trackingSink);
        trackingLog.record(0, "SAMPLE", "PIDF to 40.0 degrees", false, details());
        int initialFlushes = trackingSink.flushes;
        trackingLog.record(0.01, "SAMPLE", "PIDF to 40.1 degrees", false, details());
        expect(parse(trackingSink.toString()).size() == 2, "Changing target alone respects 20 Hz sampling");
        trackingLog.record(0.06, "SAMPLE", "PIDF to 40.6 degrees", false, details());
        expect(trackingSink.flushes == initialFlushes, "Changing target alone does not force disk flushes");
        trackingLog.record(0.061, "SAMPLE", "FAULT: No turret movement", false, details());
        expect(trackingSink.flushes == initialFlushes + 1, "Actual fault transition still flushes immediately");
        trackingLog.close();

        Locale oldLocale = Locale.getDefault();
        try {
            Locale.setDefault(Locale.GERMANY);
            StringWriter localized = new StringWriter();
            JackbotsTeleOpv2.CsvLog localLog = new JackbotsTeleOpv2.CsvLog(localized);
            localLog.record(1.25, "SAMPLE", "Tracking", true, details());
            localLog.close();
            expect(parse(localized.toString()).get(1).get(0).equals("1.25"), "Decimal separator remains a dot");
        } finally { Locale.setDefault(oldLocale); }

        Writer broken = new Writer() {
            @Override public void write(char[] b, int off, int len) throws IOException { throw new IOException("disk full"); }
            @Override public void flush() { }
            @Override public void close() { }
        };
        JackbotsTeleOpv2.CsvLog badLog = new JackbotsTeleOpv2.CsvLog(broken);
        badLog.record(0, "SAMPLE", "Tracking", false, details());
        badLog.close();
        expect(badLog.status().contains("LOGGING FAILED") && badLog.status().contains("disk full"),
                "I/O failure is reported without interrupting robot control");

        File directory = Files.createTempDirectory("jackbots-v2-csv-test-").toFile();
        try {
            for (int i = 0; i < 2; i++) {
                JackbotsTeleOpv2.CsvLog session = new JackbotsTeleOpv2.CsvLog(directory);
                session.record(0, "START", "Tracking", true, details());
                session.record(1, "STOP", "Tracking", true, details());
                session.close();
                expect(!session.status().contains("FAILED"), "File-backed session succeeds");
            }
            File[] files = directory.listFiles();
            expect(files != null && files.length == 2, "Each run creates a unique CSV");
            for (File file : files) {
                String text = new String(Files.readAllBytes(file.toPath()), StandardCharsets.UTF_8);
                expect(parse(text).size() == 3, "Closed file retains START and STOP rows");
            }
        } finally {
            File[] files = directory.listFiles();
            if (files != null) for (File file : files) Files.delete(file.toPath());
            Files.delete(directory.toPath());
        }
        System.out.println("Passed " + checks + " Jackbots v2 CSV logging checks.");
    }
}
