package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "Turret Encoder Test")
public class turretencodertest extends LinearOpMode {

    @Override
    public void runOpMode() {

        DcMotorEx turretMotor = hardwareMap.get(DcMotorEx.class, "turret");
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        telemetry.addLine("Ready — rotate turret by hand");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            telemetry.addData("Ticks", turretMotor.getCurrentPosition());
            telemetry.addLine("---");
            telemetry.addLine("Rotate turret to 90 degrees then note the tick count");
            telemetry.update();
        }
    }
}