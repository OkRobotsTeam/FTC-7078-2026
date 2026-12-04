package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Custom PIDF controller for velocity or position control.
 */
@SuppressWarnings("unused")
public class PIDController {
    private double kP;
    private double kI;
    private double kD;
    private double kF;

    private double integralSum = 0;
    private double maxIntegralOutput = 0.3; // Allow integral to supply up to 30% power adjustment
    private double lastError = 0;
    private final ElapsedTime timer = new ElapsedTime();
    private boolean firstRun = true;

    public PIDController(double kP, double kI, double kD) {
        this(kP, kI, kD, 0.0);
    }

    public PIDController(double kP, double kI, double kD, double kF) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kF = kF;
    }

    public void setPIDF(double kP, double kI, double kD, double kF) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kF = kF;
    }

    public double calculate(double target, double current) {
        double error = target - current;
        double dt = timer.seconds();
        timer.reset();

        if (firstRun || dt <= 0) {
            dt = 0.001;
            firstRun = false;
        }

        // Accumulate integral term
        integralSum += error * dt;

        // Anti-windup: clamp integral contribution to maxIntegralOutput
        double iOutput = kI * integralSum;
        if (Math.abs(iOutput) > maxIntegralOutput) {
            iOutput = Math.signum(iOutput) * maxIntegralOutput;
            if (kI != 0) {
                integralSum = iOutput / kI; // Freeze integral accumulation at max output boundary
            }
        }

        // Derivative term
        double derivative = (error - lastError) / dt;
        lastError = error;

        // PIDF output calculation
        double output = (kP * error) + iOutput + (kD * derivative) + (kF * target);

        return Range.clip(output, -1.0, 1.0);
    }

    public void reset() {
        integralSum = 0;
        lastError = 0;
        timer.reset();
        firstRun = true;
    }

    public double getMaxIntegralOutput() {
        return maxIntegralOutput;
    }

    public void setMaxIntegralOutput(double maxIntegralOutput) {
        this.maxIntegralOutput = maxIntegralOutput;
    }

    public double getKP() {
        return kP;
    }

    public void setKP(double kP) {
        this.kP = kP;
    }

    public double getKI() {
        return kI;
    }

    public void setKI(double kI) {
        this.kI = kI;
    }

    public double getKD() {
        return kD;
    }

    public void setKD(double kD) {
        this.kD = kD;
    }

    public double getKF() {
        return kF;
    }

    public void setKF(double kF) {
        this.kF = kF;
    }
}
