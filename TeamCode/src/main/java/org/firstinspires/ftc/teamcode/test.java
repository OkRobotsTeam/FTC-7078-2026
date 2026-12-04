/* Copyright (c) 2017 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/*
 * This OpMode tests motor velocity control using a custom PIDF controller.
 * Press A on Gamepad 1 to run the motor towards rpmTarget.
 * Use D-Pad buttons to adjust target RPM (Up/Down +/- 100, Right/Left +/- 10).
 */
@TeleOp(name = "Shooter Test", group = "Concept")
public class test extends LinearOpMode {

    // Tuned PIDF coefficients to eliminate steady-state error (100 RPM offset)
    public static double kP = 0.002;   // Increased P gain to respond stronger to error
    public static double kI = 0.0000;  // Increased I gain to eliminate steady-state offset
    public static double kD = 0.00005; // Derivative gain
    public static double kF = 0.00065;  // Feedforward gain to increase base power

    @Override
    public void runOpMode() {

        // Connect to motor configured with name "test"
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, "test");
        motor.setDirection(DcMotorEx.Direction.REVERSE);
        motor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        PIDController pid = new PIDController(kP, kI, kD, kF);

        // Wait for the start button
        telemetry.addData(">", "Press Start to run Motors.");
        telemetry.update();
        waitForStart();

        double rpmTarget = 1340;

        while (opModeIsActive()) {
            // Adjust target RPM using gamepad controls
            if (gamepad1.dpadRightWasPressed()) {
                rpmTarget += 10;
            }
            if (gamepad1.dpadLeftWasPressed()) {
                rpmTarget -= 10;
            }
            if (gamepad1.dpadUpWasPressed()) {
                rpmTarget += 100;
            }
            if (gamepad1.dpadDownWasPressed()) {
                rpmTarget -= 100;
            }

            double currentVelocity = motor.getVelocity();
            double motorPower;

            if (gamepad1.a) {
                // Calculate PID output power to match target velocity
                motorPower = pid.calculate(rpmTarget, currentVelocity);
                motor.setPower(motorPower);
            } else {
                pid.reset();
                motorPower = 0;
                motor.setPower(0);
            }

            telemetry.addData("Target RPM", rpmTarget);
            telemetry.addData("Current Velocity", currentVelocity);
            telemetry.addData("Error", rpmTarget - currentVelocity);
            telemetry.addData("Motor Power", motorPower);
            telemetry.update();

            sleep(20);
        }

        // Turn off motor and signal done
        motor.setPower(0);
        telemetry.update();
    }
}
