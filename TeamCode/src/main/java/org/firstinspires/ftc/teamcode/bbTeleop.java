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
    @Override
    public void runOpMode() {
        robot.init(this);
        motor = hardwareMap.get(DcMotor.class, "test");

        waitForStart();
        headingOffset = robot.odo.getHeading(AngleUnit.DEGREES);
        boolean upPressedLastTime=false;
        boolean downPressedLastTime=false;
        double power = 0;

        while (opModeIsActive()) {


            double y = -gamepad1.left_stick_y; // Remember, Y stick is reversed!
            double x = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;

            double x_transformed = x;
            double y_transformed = y;

            if (FIELD_ORIENTED) {
                double magnitude = Math.sqrt(y * y + x * x);
                double angle = Math.atan2(y, x);

                angle = angle - robot.odo.getPosition().getHeading(AngleUnit.RADIANS);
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


            robot.leftFront.setPower(y_transformed + x_transformed * 1.1 + rx);
            robot.leftBack.setPower(y_transformed - x_transformed * 1.1 + rx);
            robot.rightFront.setPower(y_transformed - x_transformed * 1.1 - rx);
            robot.rightBack.setPower(y_transformed + x_transformed * 1.1 - rx);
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
}
