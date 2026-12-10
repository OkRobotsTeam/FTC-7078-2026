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
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import com.qualcomm.robotcore.util.Range;



@TeleOp(name="Robot: TeleOp A", group="Robot")

public class bbTeleop extends LinearOpMode {
    public bbRobot robot = new bbRobot();
    private double headingOffset = 0.0;
    private static final boolean FIELD_ORIENTED = true;
    private DcMotor motor;
    private boolean upPressedLastTime = false;
    private boolean downPressedLastTime = false;

    @Override
    public void runOpMode() {
        robot.init(this);
        motor = hardwareMap.get(DcMotor.class, "test");

        waitForStart();
        headingOffset = robot.odo.getHeading(AngleUnit.DEGREES);
        double power = 0;

        while (opModeIsActive()) {


            double y = deadzoneWithCurves(-gamepad1.left_stick_y); // Remember, Y stick is reversed!
            double x = deadzoneWithCurves(gamepad1.left_stick_x);
            double rx = deadzoneWithCurves(gamepad1.right_stick_x);

            if (gamepad1.dpad_up) {
                y=1;
                x=0;
            } else if (gamepad1.dpad_down) {
                y=-1;
                x=0;
            } else if (gamepad1.dpad_left) {
                y=0;
                x=1;
            } else if (gamepad1.dpad_right) {
                y=0;
                x=-1;
            }


            double x_transformed = x;
            double y_transformed = y;


            if (FIELD_ORIENTED) {
                double magnitude = Math.sqrt(y * y + x * x);

                double angle = Math.atan2(y, x);


                angle = angle - robot.odo.getPosition().getHeading(AngleUnit.RADIANS);
                angle = angleSnap(angle);
                telemetry.addData("Heading", robot.odo.getPosition().getHeading(AngleUnit.RADIANS));

                x_transformed = Math.cos(angle) * magnitude;
                y_transformed = Math.sin(angle) * magnitude;
            }


            if (gamepad1.a) {
//                headingOffset = robot.odo.getHeading();
                robot.odo.setPosition(robot.zeroPose);
            }

            if (gamepad1.right_trigger > 0.3) {
                x_transformed = x_transformed * 0.2;
                y_transformed = y_transformed * 0.2;
                rx = rx * 0.2;
            }


            double scaleBy = Math.abs(y_transformed) + Math.abs(x_transformed) + Math.abs(rx);

            if (scaleBy == 0.0) {
                robot.leftFront.setPower(0.0);
                robot.leftBack.setPower(0.0);
                robot.rightFront.setPower(0.0);
                robot.rightBack.setPower(0.0);
            } else {
                robot.leftFront.setPower((y_transformed + x_transformed + rx) / scaleBy);
                robot.leftBack.setPower((y_transformed - x_transformed + rx) / scaleBy);
                robot.rightFront.setPower((y_transformed - x_transformed - rx) / scaleBy);
                robot.rightBack.setPower((y_transformed + x_transformed - rx) / scaleBy);
            }

        // Ramp motor speeds till stop pressed.

            if (gamepad1.dpad_up && !upPressedLastTime) {
                power = power + 0.1;
            }
            upPressedLastTime = gamepad1.dpad_up;
            if (gamepad1.dpad_down  && !downPressedLastTime) {
                power = power - 0.1;
            }
            downPressedLastTime = gamepad1.dpad_down;
        
            motor.setPower(power);
            telemetry.addData("Power", power);
            power = Range.clip(power,-1,1);


            
       

            Pose2D currentPosition = robot.odo.getPosition();
            telemetry.addData("X", currentPosition.getX(DistanceUnit.CM));
            telemetry.addData("Y", currentPosition.getY(DistanceUnit.CM));
            telemetry.addData("H", currentPosition.getHeading(AngleUnit.DEGREES));
            telemetry.addData("rx", rx);
            telemetry.update();
            robot.tickSleep();
            robot.odo.update();
        }
    }


    public double angleSnap(double angle) {
        double deadzone = Math.toRadians(5.0);
        double sector = Math.PI / 2.0; // 90 degrees between cardinal directions

        // 1. Find the nearest cardinal direction
        double nearestCardinal = Math.round(angle / sector) * sector;

        // 2. Find the signed offset from that cardinal direction (-PI/4 to +PI/4)
        double offset = angle - nearestCardinal;

        // Wrap offset safely to [-PI, PI] in case angle was outside [0, 2*PI]
        offset = Math.atan2(Math.sin(offset), Math.cos(offset));

        double snappedAngle;
        if (Math.abs(offset) <= deadzone) {
            // Snap directly to the cardinal direction
            snappedAngle = nearestCardinal;
        } else {
            // Rescale the remaining range [deadzone, PI/4] -> [0, PI/4]
            double maxOffset = sector / 2.0; // 45 degrees (PI/4)
            double scaledOffset = Math.signum(offset) * ((Math.abs(offset) - deadzone) / (maxOffset - deadzone)) * maxOffset;
            snappedAngle = nearestCardinal + scaledOffset;
        }
        return snappedAngle;
    }

    public double deadzoneWithCurves(double input) {
        input = applyDeadzone(input, 0.1);
        return (Math.pow(input, 3) * 0.7) + (input * 0.3);
    }
    public double applyDeadzone(double value, double deadzone) {
        if (Math.abs(value) <= deadzone) {
            return 0.0;
        }
        return Math.signum(value) * ((Math.abs(value) - deadzone) / (1.0 - deadzone));
    }
}
