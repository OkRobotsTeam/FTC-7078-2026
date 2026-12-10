package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Iterator;
import java.util.List;

@TeleOp(name = "Motor Characterization", group = "Diagnostics")
public class MotorCharacterization extends LinearOpMode {
    private static final String TAG = "MotorCharacterization";
    private static final String OUTPUT_FILENAME = "motor_characterization.json";
    private static final int[] POWER_LEVELS_PERCENT = {20, 40, 60, 80, 100};
    private static final String[] DIRECTIONS = {
            "FORWARD", "BACKWARD", "LEFT", "RIGHT", "TURN_LEFT", "TURN_RIGHT"
    };
    private static final long SAMPLE_PERIOD_NANOS = 20_000_000L;

    private final List<Sample> dataset = new ArrayList<>();
    private final boolean[][] recordedCombinations =
            new boolean[DIRECTIONS.length][POWER_LEVELS_PERCENT.length];

    private DcMotorEx leftFront;
    private DcMotorEx leftBack;
    private DcMotorEx rightFront;
    private DcMotorEx rightBack;
    private VoltageSensor voltageSensor;

    private static final class Sample {
        final String direction;
        final int powerPercent;
        final int trial;
        final double motorPower;
        final double inputSpeed;
        final double outputSpeed;
        final double acceleration;
        final double dtMs;
        final double elapsedMs;
        final double batteryVoltage;
        final double[] wheelPowers;

        Sample(String direction, int powerPercent, int trial, double inputSpeed,
               double outputSpeed, double dtMs, double elapsedMs,
               double batteryVoltage, double[] wheelPowers) {
            this.direction = direction;
            this.powerPercent = powerPercent;
            this.trial = trial;
            this.motorPower = powerPercent / 100.0;
            this.inputSpeed = inputSpeed;
            this.outputSpeed = outputSpeed;
            this.dtMs = dtMs;
            this.elapsedMs = elapsedMs;
            this.acceleration = (outputSpeed - inputSpeed) / (dtMs / 1000.0);
            this.batteryVoltage = batteryVoltage;
            this.wheelPowers = wheelPowers;
        }
    }

    @Override
    public void runOpMode() throws InterruptedException {
        try {
            initializeDrive();
            telemetry.addLine("Hold one direction button to record; release to stop.");
            telemetry.addLine("D-pad: drive | A/B: turn left/right | bumpers: power");
            telemetry.addLine("X: save dataset and finish");
            telemetry.update();

            waitForStart();
            if (!opModeIsActive()) {
                return;
            }

            int powerIndex = 0;
            int trialNumber = 0;
            boolean previousLeftBumper = false;
            boolean previousRightBumper = false;
            boolean previousX = false;
            String activeTrialKey = null;
            long opModeStartNanos = System.nanoTime();
            long nextTelemetryNanos = opModeStartNanos;
            long nextCycleNanos = opModeStartNanos;

            while (opModeIsActive()) {
                long cycleStartNanos = System.nanoTime();
                boolean leftBumper = gamepad1.left_bumper;
                boolean rightBumper = gamepad1.right_bumper;
                boolean xPressed = gamepad1.x;

                if (rightBumper && !previousRightBumper) {
                    powerIndex = Math.min(powerIndex + 1, POWER_LEVELS_PERCENT.length - 1);
                }
                if (leftBumper && !previousLeftBumper) {
                    powerIndex = Math.max(powerIndex - 1, 0);
                }
                previousLeftBumper = leftBumper;
                previousRightBumper = rightBumper;

                if (xPressed && !previousX) {
                    break;
                }
                previousX = xPressed;

                String direction = getSelectedDirection();
                int directionCount = countDirectionButtons();
                double motorPower = POWER_LEVELS_PERCENT[powerIndex] / 100.0;
                double[] wheelPowers = getWheelPowers(direction, motorPower);

                if (direction != null) {
                    String trialKey = direction + ":" + POWER_LEVELS_PERCENT[powerIndex];
                    if (!trialKey.equals(activeTrialKey)) {
                        activeTrialKey = trialKey;
                        trialNumber++;
                    }
                } else {
                    activeTrialKey = null;
                }

                double inputSpeed = direction == null ? 0.0 : getProjectedSpeed(direction);
                setWheelPowers(wheelPowers);
                long deadlineNanos = Math.max(nextCycleNanos + SAMPLE_PERIOD_NANOS,
                        cycleStartNanos + SAMPLE_PERIOD_NANOS);
                waitUntil(deadlineNanos);

                if (!opModeIsActive()) {
                    break;
                }

                long sampleNanos = System.nanoTime();
                double dtMs = (sampleNanos - cycleStartNanos) / 1_000_000.0;
                if (direction != null) {
                    double outputSpeed = getProjectedSpeed(direction);
                    double batteryVoltage = voltageSensor == null
                            ? Double.NaN : voltageSensor.getVoltage();
                    dataset.add(new Sample(
                            direction,
                            POWER_LEVELS_PERCENT[powerIndex],
                            trialNumber,
                            inputSpeed,
                            outputSpeed,
                            dtMs,
                            (sampleNanos - opModeStartNanos) / 1_000_000.0,
                            batteryVoltage,
                            wheelPowers));
                    recordedCombinations[directionIndex(direction)][powerIndex] = true;
                }

                nextCycleNanos = deadlineNanos;
                if (sampleNanos > deadlineNanos + SAMPLE_PERIOD_NANOS) {
                    nextCycleNanos = sampleNanos;
                }

                if (sampleNanos >= nextTelemetryNanos) {
                    showStatus(direction, directionCount, powerIndex);
                    telemetry.update();
                    nextTelemetryNanos = sampleNanos + 100_000_000L;
                }
            }

            telemetry.addLine("Saving characterization data...");
            telemetry.update();
        } finally {
            setWheelPowers(new double[4]);
            try {
                File output = saveDataset();
                telemetry.addData("Dataset saved", output.getAbsolutePath());
                telemetry.update();
            } catch (IOException | JSONException e) {
                RobotLog.ee(TAG, e, "Could not save characterization dataset");
                telemetry.addData("Dataset save failed", e.getMessage());
                telemetry.update();
            }
        }
    }

    private void initializeDrive() {
        leftFront = hardwareMap.get(DcMotorEx.class, "leftFront");
        rightFront = hardwareMap.get(DcMotorEx.class, "rightFront");
        rightBack = hardwareMap.get(DcMotorEx.class, "rightBack");
        leftBack = hardwareMap.get(DcMotorEx.class, "leftBack");

        leftFront.setDirection(DcMotor.Direction.REVERSE);
        leftBack.setDirection(DcMotor.Direction.REVERSE);
        rightFront.setDirection(DcMotor.Direction.FORWARD);
        rightBack.setDirection(DcMotor.Direction.FORWARD);

        for (DcMotorEx motor : getMotors()) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        Iterator<VoltageSensor> sensors = hardwareMap.voltageSensor.iterator();
        if (sensors.hasNext()) {
            voltageSensor = sensors.next();
        }
    }

    private DcMotorEx[] getMotors() {
        return new DcMotorEx[]{leftFront, leftBack, rightFront, rightBack};
    }

    private int countDirectionButtons() {
        return (gamepad1.dpad_up ? 1 : 0)
                + (gamepad1.dpad_down ? 1 : 0)
                + (gamepad1.dpad_left ? 1 : 0)
                + (gamepad1.dpad_right ? 1 : 0)
                + (gamepad1.a ? 1 : 0)
                + (gamepad1.b ? 1 : 0);
    }

    private String getSelectedDirection() {
        if (countDirectionButtons() != 1) {
            return null;
        }
        if (gamepad1.dpad_up) return "FORWARD";
        if (gamepad1.dpad_down) return "BACKWARD";
        if (gamepad1.dpad_left) return "LEFT";
        if (gamepad1.dpad_right) return "RIGHT";
        if (gamepad1.a) return "TURN_LEFT";
        if (gamepad1.b) return "TURN_RIGHT";
        return null;
    }

    private double[] getWheelPowers(String direction, double power) {
        if (direction == null) {
            return new double[4];
        }
        switch (direction) {
            case "FORWARD":
                return new double[]{power, power, power, power};
            case "BACKWARD":
                return new double[]{-power, -power, -power, -power};
            case "LEFT":
                return new double[]{-power, power, power, -power};
            case "RIGHT":
                return new double[]{power, -power, -power, power};
            case "TURN_LEFT":
                return new double[]{-power, -power, power, power};
            case "TURN_RIGHT":
                return new double[]{power, power, -power, -power};
            default:
                throw new IllegalArgumentException("Unknown direction: " + direction);
        }
    }

    private void setWheelPowers(double[] powers) {
        if (leftFront == null || leftBack == null || rightFront == null || rightBack == null) {
            return;
        }
        leftFront.setPower(powers[0]);
        leftBack.setPower(powers[1]);
        rightFront.setPower(powers[2]);
        rightBack.setPower(powers[3]);
    }

    private double getProjectedSpeed(String direction) {
        double lf = leftFront.getVelocity();
        double lb = leftBack.getVelocity();
        double rf = rightFront.getVelocity();
        double rb = rightBack.getVelocity();
        double forward = (lf + lb + rf + rb) / 4.0;
        double strafeRight = (lf - lb - rf + rb) / 4.0;
        double turnRight = (lf + lb - rf - rb) / 4.0;

        switch (direction) {
            case "FORWARD": return forward;
            case "BACKWARD": return -forward;
            case "LEFT": return -strafeRight;
            case "RIGHT": return strafeRight;
            case "TURN_LEFT": return -turnRight;
            case "TURN_RIGHT": return turnRight;
            default: throw new IllegalArgumentException("Unknown direction: " + direction);
        }
    }

    private void waitUntil(long deadlineNanos) throws InterruptedException {
        while (opModeIsActive()) {
            long remainingNanos = deadlineNanos - System.nanoTime();
            if (remainingNanos <= 0) {
                return;
            }
            if (remainingNanos > 2_000_000L) {
                sleep(Math.max(1, (remainingNanos - 1_000_000L) / 1_000_000L));
            } else {
                idle();
            }
        }
    }

    private void showStatus(String activeDirection, int directionCount, int powerIndex) {
        telemetry.addData("Power", "%d%% (LB/RB to change)",
                POWER_LEVELS_PERCENT[powerIndex]);
        telemetry.addData("Recording", activeDirection == null
                ? (directionCount > 1 ? "No - press only one direction" : "No")
                : activeDirection);
        telemetry.addData("Progress", "%d / %d combinations",
                getRecordedCombinationCount(), DIRECTIONS.length * POWER_LEVELS_PERCENT.length);
        if (voltageSensor == null) {
            telemetry.addLine("No voltage sensor found; motor voltage will be null in JSON");
        }

        for (String direction : DIRECTIONS) {
            StringBuilder row = new StringBuilder(direction).append(": ");
            for (int power : POWER_LEVELS_PERCENT) {
                row.append(power).append("% ")
                        .append(hasSamples(direction, power) ? "Y" : "-")
                        .append("  ");
            }
            telemetry.addLine(row.toString());
        }
        telemetry.addLine("Hold dpad direction or A/B; release between runs. X saves/exits.");
    }

    private boolean hasSamples(String direction, int powerPercent) {
        int directionIndex = directionIndex(direction);
        int powerIndex = powerIndex(powerPercent);
        return directionIndex >= 0 && powerIndex >= 0
                && recordedCombinations[directionIndex][powerIndex];
    }

    private int getRecordedCombinationCount() {
        int count = 0;
        for (boolean[] direction : recordedCombinations) {
            for (boolean recorded : direction) {
                if (recorded) count++;
            }
        }
        return count;
    }

    private int directionIndex(String direction) {
        for (int i = 0; i < DIRECTIONS.length; i++) {
            if (DIRECTIONS[i].equals(direction)) return i;
        }
        return -1;
    }

    private int powerIndex(int powerPercent) {
        for (int i = 0; i < POWER_LEVELS_PERCENT.length; i++) {
            if (POWER_LEVELS_PERCENT[i] == powerPercent) return i;
        }
        return -1;
    }

    private File saveDataset() throws IOException, JSONException {
        File output = AppUtil.getInstance().getSettingsFile(OUTPUT_FILENAME);
        File parent = output.getParentFile();
        if (parent != null && !parent.exists() && !parent.mkdirs()) {
            throw new IOException("Unable to create output directory: " + parent);
        }

        JSONObject json = buildJson();
        try (Writer writer = new OutputStreamWriter(
                new FileOutputStream(output), StandardCharsets.UTF_8)) {
            writer.write(json.toString(2));
            writer.flush();
        }
        return output;
    }

    private JSONObject buildJson() throws JSONException {
        JSONObject root = new JSONObject();
        root.put("schemaVersion", 1);
        root.put("samplePeriodMs", 20);
        root.put("speedUnits", "projected drive encoder ticks per second");
        root.put("motorPowerUnits", "fraction of full power; estimated voltage is power * batteryVoltageV");
        root.put("directions", new JSONArray(Arrays.asList(DIRECTIONS)));
        root.put("powerLevelsPercent", new JSONArray(POWER_LEVELS_PERCENT));
        root.put("batteryVoltageSensorAvailable", voltageSensor != null);

        JSONArray samples = new JSONArray();
        for (Sample sample : dataset) {
            JSONObject row = new JSONObject();
            row.put("direction", sample.direction);
            row.put("powerPercent", sample.powerPercent);
            row.put("motorPower", sample.motorPower);
            row.put("trial", sample.trial);
            row.put("elapsedMs", sample.elapsedMs);
            row.put("dtMs", sample.dtMs);
            row.put("inputSpeed", sample.inputSpeed);
            row.put("outputSpeed", sample.outputSpeed);
            row.put("acceleration", sample.acceleration);
            row.put("batteryVoltageV", finiteOrNull(sample.batteryVoltage));

            JSONObject wheelPowers = new JSONObject();
            wheelPowers.put("leftFront", sample.wheelPowers[0]);
            wheelPowers.put("leftBack", sample.wheelPowers[1]);
            wheelPowers.put("rightFront", sample.wheelPowers[2]);
            wheelPowers.put("rightBack", sample.wheelPowers[3]);
            row.put("wheelPowers", wheelPowers);

            JSONObject estimatedVoltages = new JSONObject();
            estimatedVoltages.put("leftFront", estimatedVoltage(sample, 0));
            estimatedVoltages.put("leftBack", estimatedVoltage(sample, 1));
            estimatedVoltages.put("rightFront", estimatedVoltage(sample, 2));
            estimatedVoltages.put("rightBack", estimatedVoltage(sample, 3));
            row.put("estimatedWheelVoltagesV", estimatedVoltages);
            samples.put(row);
        }
        root.put("dataset", samples);

        JSONArray analysis = new JSONArray();
        for (String direction : DIRECTIONS) {
            for (int power : POWER_LEVELS_PERCENT) {
                analysis.put(summarize(direction, power));
            }
        }
        root.put("analysis", analysis);
        root.put("recordedCombinationCount", getRecordedCombinationCount());
        root.put("totalCombinations", DIRECTIONS.length * POWER_LEVELS_PERCENT.length);
        return root;
    }

    private Object finiteOrNull(double value) {
        return Double.isFinite(value) ? value : JSONObject.NULL;
    }

    private Object estimatedVoltage(Sample sample, int wheelIndex) {
        if (!Double.isFinite(sample.batteryVoltage)) {
            return JSONObject.NULL;
        }
        return sample.wheelPowers[wheelIndex] * sample.batteryVoltage;
    }

    private JSONObject summarize(String direction, int powerPercent) throws JSONException {
        JSONObject summary = new JSONObject();
        summary.put("direction", direction);
        summary.put("powerPercent", powerPercent);

        int latestTrial = -1;
        double maxSpeed = 0.0;
        int sampleCount = 0;
        for (Sample sample : dataset) {
            if (sample.direction.equals(direction) && sample.powerPercent == powerPercent) {
                latestTrial = Math.max(latestTrial, sample.trial);
                maxSpeed = Math.max(maxSpeed, Math.abs(sample.outputSpeed));
                sampleCount++;
            }
        }

        summary.put("recorded", sampleCount > 0);
        summary.put("sampleCount", sampleCount);
        summary.put("peakOutputSpeed", sampleCount == 0 ? JSONObject.NULL : maxSpeed);
        if (sampleCount == 0) {
            summary.put("latestTrial", JSONObject.NULL);
            summary.put("latestTrialTailAverageSpeed", JSONObject.NULL);
            summary.put("latestTrialSampleCount", 0);
            return summary;
        }

        double tailTotal = 0.0;
        int tailCount = 0;
        for (int i = dataset.size() - 1; i >= 0 && tailCount < 10; i--) {
            Sample sample = dataset.get(i);
            if (sample.direction.equals(direction)
                    && sample.powerPercent == powerPercent
                    && sample.trial == latestTrial) {
                tailTotal += sample.outputSpeed;
                tailCount++;
            }
        }
        summary.put("latestTrial", latestTrial);
        summary.put("latestTrialTailAverageSpeed", tailTotal / tailCount);
        summary.put("latestTrialSampleCount", tailCount);
        return summary;
    }
}
