package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * A CSV file on the Control Hub, one per run: {@code /sdcard/FIRST/logs14200/<name>_<date>.csv}. Copy it off with
 * {@code adb pull /sdcard/FIRST/logs14200}. A storage error never stops the OpMode: logging just ends and
 * {@link #status} says why.
 */
public class CsvLog {

    private BufferedWriter out;
    private String status;

    public CsvLog(String name, String header) {
        File dir = new File(AppUtil.FIRST_FOLDER, "logs14200");
        File file = new File(dir, name + "_"
                + new SimpleDateFormat("yyyy-MM-dd_HH-mm-ss", Locale.US).format(new Date()) + ".csv");
        try {
            if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("can't create " + dir);
            out = new BufferedWriter(new FileWriter(file));
            status = file.getName();
            line(header);
        } catch (IOException e) {
            fail(e);
        }
    }

    public void line(String csv) {
        if (out == null) return;
        try {
            out.write(csv);
            out.newLine();
        } catch (IOException e) {
            fail(e);
        }
    }

    /** Call from the OpMode's {@code stop()}, or the end of the file is lost. */
    public void close() {
        if (out == null) return;
        try {
            out.close();
            out = null;
        } catch (IOException e) {
            fail(e);
        }
    }

    /** The file name, or the error that stopped logging. */
    public String status() {
        return status;
    }

    private void fail(IOException e) {
        out = null;
        status = "FAILED: " + e.getMessage();
    }
}
