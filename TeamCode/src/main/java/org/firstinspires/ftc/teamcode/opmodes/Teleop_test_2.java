package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.MecanumDrive;

@TeleOp
public class Teleop_test_2 extends LinearOpMode {

    @Override
    public void runOpMode() {

        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
        turretv2 turret = new turretv2(hardwareMap);

        // Your scoring target on the field
        Pose2d targetPose = new Pose2d(72, 72, 0);

        turret.on();

        telemetry.addLine("Ready — make sure turret is facing FORWARD before starting");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {

            // 1. Update odometry
            drive.updatePoseEstimate();
            Pose2d robotPose = drive.localizer.getPose();

            // 2. Drive
            drive.setDrivePowers(new PoseVelocity2d(
                    new Vector2d(
                            -gamepad1.left_stick_y,
                            -gamepad1.left_stick_x
                    ),
                    -gamepad1.right_stick_x
            ));

            // 3. Turret
            if (gamepad1.right_bumper) {
                turret.automatic();
                turret.face(targetPose, robotPose);
            } else if (Math.abs(gamepad2.left_stick_x) > 0.05) {
                turret.manual(gamepad2.left_stick_x);
            } else {
                turret.automatic();
            }

            // 4. Run PIDF
            turret.periodic();

            // 5. Telemetry
            telemetry.addData("Robot X", robotPose.position.x);
            telemetry.addData("Robot Y", robotPose.position.y);
            telemetry.addData("Robot Heading (deg)", Math.toDegrees(robotPose.heading.toDouble()));
            telemetry.addData("Turret Yaw (deg)", Math.toDegrees(turret.getYaw()));
            telemetry.addData("Turret Target (deg)", Math.toDegrees(turret.getTurretTarget() * turretv2.rpt));
            telemetry.addData("Turret Current Ticks", turret.getTurret());
            telemetry.addData("Turret Target Ticks", turret.getTurretTarget());
            telemetry.addData("Angle To Target (deg)", Math.toDegrees(Math.atan2(
                    targetPose.position.y - robotPose.position.y,
                    targetPose.position.x - robotPose.position.x)));
            telemetry.addData("Turret Error", turret.getError());
            telemetry.addData("Turret Power", turret.power);
            telemetry.addData("Turret Ready", turret.isReady());
            telemetry.update();
        }
    }
}