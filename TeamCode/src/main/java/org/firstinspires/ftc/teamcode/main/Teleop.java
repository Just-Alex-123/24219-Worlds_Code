package org.firstinspires.ftc.teamcode.main;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.MecanumDrive;

@TeleOp
public class Teleop extends LinearOpMode {
    //    private GoBildaPinpointDriver pinpoint;
    private DcMotor frontLeft, frontRight, backLeft, backRight;

    private MecanumDrive drive;
    private intake_sub intake;
    private shooter_sub shooter;
    private turret_sub turret;
    private Servo rgb, hood;

    // REV Blinkin servo positions
    private static final double LED_OFF = 0.0;   // Flywheel off
    private static final double LED_RED = 0.29;  // Ramping up
    private static final double LED_YELLOW = 0.45;  // At target (≥90%)

    @Override
    public void runOpMode() {
//        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
//        pinpoint.setOffsets(-2, -5, DistanceUnit.INCH);
//        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
//        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        frontLeft = hardwareMap.get(DcMotor.class, "fl");
        frontRight = hardwareMap.get(DcMotor.class, "fr");
        backLeft = hardwareMap.get(DcMotor.class, "bl");
        backRight = hardwareMap.get(DcMotor.class, "br");
        rgb = hardwareMap.get(Servo.class, "rgb");
        hood = hardwareMap.get(Servo.class, "hood");
        drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
        shooter = new shooter_sub(hardwareMap);
        intake = new intake_sub(hardwareMap);
        turret = new turret_sub(hardwareMap);

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        turret.on();

        // --- Init loop — goal selection ---
        boolean isBlue = true;
        boolean prevY = false;

        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.y && !prevY) isBlue = !isBlue;
            prevY = gamepad1.y;

            telemetry.addLine("=== INIT — SELECT GOAL ===");
            telemetry.addData("Selected Goal", isBlue ? "BLUE (72, 72)" : "RED  (72, -72)");
            telemetry.addLine("Y → toggle BLUE / RED");
            telemetry.addLine("START → confirm and begin match");
            telemetry.update();
        }

        if (isStopRequested()) return;

        shooter.setGoal(isBlue);
        turret.setGoal(isBlue);
        hood.setPosition(1);
        waitForStart();

        // --- Toggle state ---
        boolean autoAim = false;
        boolean prevRB = false;

        // --- Main loop ---
        while (opModeIsActive()) {

            drive.updatePoseEstimate();
            Pose2d robotPose = drive.localizer.getPose();

            // --- RGB Indicator based on flywheel state ---
            double target = shooter.getTargetVelocity();
            double leftVel = shooter.getLeftVelocity();
            double rightVel = shooter.getRightVelocity();

            if (!shooter.isEnabled() || target == 0) {
                // Flywheel off
                rgb.setPosition(LED_OFF);
            } else if (rightVel >= target * 0.95) {
                // At or above 90% of target — ready
                rgb.setPosition(LED_YELLOW);
            } else {
                // Still ramping up
                rgb.setPosition(LED_RED);
            }

            // Pose reset
            if (gamepad1.x) {
                if (shooter.isBlueGoal()) {
                    drive.localizer.setPose(new Pose2d(19.65, 57, Math.toRadians(90)));
                } else {
                    drive.localizer.setPose(new Pose2d(9, -46, Math.toRadians(-90)));
                }
            }
//            if (target >= 1800) {
//                hood.setPosition(0.55);
//            } else if (target < 1800 || target > 1500){
//                hood.setPosition(0.8);
//            } else {
//                hood.setPosition(1);
//            }
            if (shooter.isEnabled() || target > 1800) {
                // Flywheel off
                hood.setPosition(0.3);
            } else if (shooter.isEnabled() || target < 1800 || target > 1500) {
                // At or above 90% of target — ready
                hood.setPosition(0.75);
            } else {
                // Still ramping up
                hood.setPosition(1);
            }
            // --- Drivetrain ---
            double axial = -gamepad1.left_stick_y;
            double lateral = gamepad1.left_stick_x;
            double yaw = gamepad1.right_stick_x;

            double flPower = axial + lateral + yaw;
            double frPower = axial - lateral - yaw;
            double blPower = axial - lateral + yaw;
            double brPower = axial + lateral - yaw;

            double maxPower = Math.max(1.0, Math.abs(flPower));
            maxPower = Math.max(maxPower, Math.abs(frPower));
            maxPower = Math.max(maxPower, Math.abs(blPower));
            maxPower = Math.max(maxPower, Math.abs(brPower));

            frontLeft.setPower(flPower / maxPower);
            frontRight.setPower(frPower / maxPower);
            backLeft.setPower(blPower / maxPower);
            backRight.setPower(brPower / maxPower);

            // --- Subsystems ---
            shooter.update(gamepad1.left_bumper, gamepad1.y, robotPose);
            intake.update(gamepad1.left_trigger > 0.5);

            // Right bumper = toggle auto aim
            // Gamepad2 left stick = manual turret (also disables auto aim)
            boolean currentRB = gamepad1.right_bumper;
            if (currentRB && !prevRB) autoAim = !autoAim;
            prevRB = currentRB;

            if (autoAim) {
                turret.automatic();
                turret.face(turret.goalPose, robotPose);
            } else if (Math.abs(gamepad2.left_stick_x) > 0.05) {
                autoAim = false;
                turret.manual(gamepad2.left_stick_x);
            } else {
                turret.automatic();
            }
            turret.periodic();

            // --- Telemetry ---
            telemetry.addLine("=== ADAPTIVE SHOOTER ===");
            telemetry.addData("Goal", shooter.getSelectedGoal());
            telemetry.addData("Shooter", shooter.isEnabled() ? "ON" : "OFF");
            telemetry.addData("Gate", shooter.isGateOpen() ? "OPEN" : "CLOSED");
            telemetry.addData("Robot X (in)", String.format("%.2f", robotPose.position.x));
            telemetry.addData("Robot Y (in)", String.format("%.2f", robotPose.position.y));
            telemetry.addData("dX (in)", String.format("%.2f", shooter.getDx()));
            telemetry.addData("dY (in)", String.format("%.2f", shooter.getDy()));
            telemetry.addData("Distance (in)", String.format("%.2f", shooter.getDistance()));
            telemetry.addData("Target Velocity", String.format("%.0f ticks/s", target));
            telemetry.addData("fwL Velocity", String.format("%.0f ticks/s", leftVel));
            telemetry.addData("fwR Velocity", String.format("%.0f ticks/s", rightVel));
            telemetry.addData("fwL Error", String.format("%.0f ticks/s", target - leftVel));
            telemetry.addData("fwR Error", String.format("%.0f ticks/s", target - rightVel));
            telemetry.addData("PIDF", String.format("P%.1f I%.1f D%.1f F%.1f",
                    shooter_sub.PIDF_P, shooter_sub.PIDF_I,
                    shooter_sub.PIDF_D, shooter_sub.PIDF_F));
            telemetry.addData("Shooter Ready", shooter.isReady() ? "✓ YES" : "✗ Spinning up...");
            telemetry.addData("RGB State", !shooter.isEnabled() || target == 0 ? "OFF"
                    : rightVel >= target * 0.90 ? "YELLOW (Ready)"
                    : "RED (Ramping)");
            telemetry.addLine();
            telemetry.addLine("Left Bumper → toggle shooter  |  Y (hold) → open gate  |  RB → toggle aim");
            turret.telemetry(robotPose, telemetry);
            telemetry.update();
        }

        rgb.setPosition(LED_OFF);
    }
}
