package org.firstinspires.ftc.teamcode.testcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp
public class servo_reset extends LinearOpMode {

    Servo servo;

    @Override
    public void runOpMode() {

        servo = hardwareMap.get(Servo.class, "hood");

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.y) {
                servo.setPosition(1);
            } else if (gamepad1.x) {
                servo.setPosition(0.25);
            } else if (gamepad1.b){
                servo.setPosition(0.5);
            } else if (gamepad1.a){
                servo.setPosition(0.75);
            }
            // Give the servo a moment to move before ending the OpMode
        }
    }
}