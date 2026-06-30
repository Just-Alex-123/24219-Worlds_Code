package org.firstinspires.ftc.teamcode.testcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

@Config
@TeleOp
public class PIDF_tuning extends LinearOpMode {

    private DcMotorEx fwL, fwR;
    private DcMotor intake, frontLeft, frontRight, backLeft, backRight;
    private Servo gate;
    private CRServo cr;

    public static double P = 20;
    public static double I = 5;
    public static double D = 0;
    public static double F = 13.5;
    public static double TARGET_VELOCITY = 1400;
    public static double VELOCITY_STEP = 50;

    private boolean dpadUpPrev   = false;
    private boolean dpadDownPrev = false;
    private boolean rbPrev       = false;
    private boolean ltPrev       = false;
    private boolean flywheelOn   = false;
    private boolean intakeOn     = false;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        fwL        = hardwareMap.get(DcMotorEx.class, "fwL");
        fwR        = hardwareMap.get(DcMotorEx.class, "fwR");
        intake     = hardwareMap.get(DcMotor.class,   "intake");
        gate       = hardwareMap.get(Servo.class,     "gate");
        cr         = hardwareMap.get(CRServo.class,   "cr");
        frontLeft  = hardwareMap.get(DcMotor.class,   "fl");
        frontRight = hardwareMap.get(DcMotor.class,   "fr");
        backLeft   = hardwareMap.get(DcMotor.class,   "bl");
        backRight  = hardwareMap.get(DcMotor.class,   "br");

        fwL.setDirection(DcMotorEx.Direction.FORWARD);
        fwR.setDirection(DcMotorEx.Direction.REVERSE);
        fwL.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        fwR.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        fwL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        fwR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        gate.setPosition(0.5);
        waitForStart();

        while (opModeIsActive()) {

            // --- PIDF Update ---
            PIDFCoefficients coeffs = new PIDFCoefficients(P, I, D, F);
            fwL.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, coeffs);
            fwR.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, coeffs);

            // --- Velocity Adjustment (dpad) ---
            if (gamepad1.dpad_up && !dpadUpPrev)     TARGET_VELOCITY += VELOCITY_STEP;
            if (gamepad1.dpad_down && !dpadDownPrev) TARGET_VELOCITY -= VELOCITY_STEP;
            dpadUpPrev   = gamepad1.dpad_up;
            dpadDownPrev = gamepad1.dpad_down;

            // --- Flywheel Toggle (right bumper) ---
            if (gamepad1.right_bumper && !rbPrev) {
                flywheelOn = !flywheelOn;
                if (flywheelOn) {
                    fwL.setVelocity(TARGET_VELOCITY);
                    fwR.setVelocity(TARGET_VELOCITY);
                } else {
                    fwL.setVelocity(0);
                    fwR.setVelocity(0);
                }
            }
            rbPrev = gamepad1.right_bumper;

            // --- Intake Toggle (left trigger) ---
            boolean ltCurr = gamepad1.left_trigger > 0.5;
            if (ltCurr && !ltPrev) {
                intakeOn = !intakeOn;
                intake.setPower(intakeOn ? 1.0 : 0.0);
            }
            ltPrev = ltCurr;

            // --- Gate (Y held) ---
            if (gamepad1.y) {
                gate.setPosition(0.45);
                cr.setPower(-1);
            } else {
                gate.setPosition(0.5);
                cr.setPower(0);
            }

            // --- Mecanum Drive (joysticks) ---
            double drive  = -gamepad1.left_stick_y;
            double strafe =  gamepad1.left_stick_x;
            double turn   =  gamepad1.right_stick_x;

            frontLeft.setPower(drive + strafe + turn);
            frontRight.setPower(drive - strafe - turn);
            backLeft.setPower(drive - strafe + turn);
            backRight.setPower(drive + strafe - turn);

            // --- Telemetry ---
            telemetry.addData("Flywheel",        flywheelOn ? "ON" : "OFF");
            telemetry.addData("Target Velocity", TARGET_VELOCITY);
            telemetry.addData("Left Actual",     fwL.getVelocity());
            telemetry.addData("Right Actual",    fwR.getVelocity());
            telemetry.addData("Error L",         TARGET_VELOCITY - fwL.getVelocity());
            telemetry.addData("Intake",          intakeOn ? "ON" : "OFF");
            telemetry.addData("Gate Open",       gamepad1.y);
            telemetry.update();
        }
    }
}