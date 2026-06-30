package org.firstinspires.ftc.teamcode.auto;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.MecanumDrive;

@Autonomous
public class blue_far extends LinearOpMode {

    public static double PIDF_P = 25;
    public static double PIDF_I = 2;
    public static double PIDF_D = 0.0;
    public static double PIDF_F = 13.5;

    private Servo gate, hood;
    private DcMotorEx fwL, fwR, turret;
    private DcMotor intake;
    private CRServo cr;

    // Tracks the current flywheel target so telemetry can read it
    private double fwTargetVelocity = 0;

    public Action fw_run(double velocity) {
        return new InstantAction(() -> {
            fwTargetVelocity = velocity;
            fwL.setVelocity(velocity);
            fwR.setVelocity(velocity);
        });
    }

    public Action t_turn(double targetPosition, double power) {
        return new InstantAction(() -> {
            turret.setTargetPosition((int) targetPosition);
            turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            turret.setPower(power);
        });
    }

    public Action intake_mode(double power) {
        return new InstantAction(() -> intake.setPower(power));
    }


    public Action gate_mode(boolean open) {
        return new InstantAction(() -> {
            if (open) {
                gate.setPosition(0.45);
                cr.setPower(1);
            } else {
                gate.setPosition(0.49);
                cr.setPower(0);
            }
        });
    }

    // Runs in parallel with the path — updates telemetry every loop tick
    public Action telemetryAction() {
        return (packet) -> {
            // --- Flywheel ---
            double fwLActual = fwL.getVelocity();
            double fwRActual = fwR.getVelocity();
            double fwLError  = fwTargetVelocity - fwLActual;
            double fwRError  = fwTargetVelocity - fwRActual;

            telemetry.addLine("=== Flywheel ===");
            telemetry.addData("FW Target  (ticks/s)", "%.0f", fwTargetVelocity);
            telemetry.addData("FW L Actual(ticks/s)", "%.0f", fwLActual);
            telemetry.addData("FW L Error (ticks/s)", "%.0f", fwLError);
            telemetry.addData("FW R Actual(ticks/s)", "%.0f", fwRActual);
            telemetry.addData("FW R Error (ticks/s)", "%.0f", fwRError);
            telemetry.update();

            return true;
        };
    }

    @Override
    public void runOpMode() throws InterruptedException {
        fwL    = hardwareMap.get(DcMotorEx.class, "fwL");
        fwR    = hardwareMap.get(DcMotorEx.class, "fwR");
        gate   = hardwareMap.get(Servo.class,     "gate");
        hood   = hardwareMap.get(Servo.class,     "hood");
        turret = hardwareMap.get(DcMotorEx.class, "turret");
        intake = hardwareMap.get(DcMotor.class,   "intake");
        cr     = hardwareMap.get(CRServo.class,   "cr");

        fwL.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        fwR.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        fwL.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        fwR.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        PIDFCoefficients pidf = new PIDFCoefficients(PIDF_P, PIDF_I, PIDF_D, PIDF_F);
        fwL.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
        fwR.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);

        fwL.setDirection(DcMotorSimple.Direction.FORWARD);
        fwR.setDirection(DcMotorSimple.Direction.REVERSE);

        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setTargetPosition(0);
        turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        Pose2d beginPose = new Pose2d(new Vector2d(-64, 8), Math.toRadians(90));
        MecanumDrive drive = new MecanumDrive(hardwareMap, beginPose);
        gate.setPosition(0.5);
        hood.setPosition(0.3);
        waitForStart();

        if (opModeIsActive()) {
            Action path = drive.actionBuilder(beginPose)
                    .stopAndAdd(fw_run(2650))
                    .stopAndAdd(t_turn(-403, .8))
                    .splineToLinearHeading(new Pose2d(-44, 8, Math.toRadians(90)), Math.toRadians(1))
                    .waitSeconds(3)
                    .stopAndAdd(intake_mode(1))
                    .stopAndAdd(gate_mode(true))
                    .waitSeconds(1.3)
                    .stopAndAdd(gate_mode(false))
                    .splineToLinearHeading(new Pose2d(-30, 32, Math.toRadians(90)), Math.toRadians(1))
                    .splineToLinearHeading(new Pose2d(-30, 65, Math.toRadians(90)), Math.toRadians(1))

                    .splineToLinearHeading(new Pose2d(-53, 20, Math.toRadians(90)), Math.toRadians(1))
                    .stopAndAdd(t_turn(-440, .8))
                    .waitSeconds(0.5)
                    .stopAndAdd(gate_mode(true))
                    .waitSeconds(1.3)
                    .stopAndAdd(gate_mode(false))

                    .splineToLinearHeading(new Pose2d(-55, 70, Math.toRadians(90)), Math.toRadians(1))
                    .waitSeconds(0.3)
                    .splineToLinearHeading(new Pose2d(-64, 70, Math.toRadians(90)), Math.toRadians(1))
                    .waitSeconds(0.2)
                    .splineToLinearHeading(new Pose2d(-53, 20, Math.toRadians(90)), Math.toRadians(1))
                    .stopAndAdd(gate_mode(true))
                    .waitSeconds(1.3)
                    .stopAndAdd(gate_mode(false))


                    .splineToLinearHeading(new Pose2d(-30, 70, Math.toRadians(90)), Math.toRadians(1))

                    .splineToLinearHeading(new Pose2d(-53, 20, Math.toRadians(90)), Math.toRadians(1))
                    .stopAndAdd(gate_mode(true))
                    .waitSeconds(1.3)
                    .stopAndAdd(gate_mode(false))


                    .stopAndAdd(t_turn(0, 0.5))
                    .splineToLinearHeading(new Pose2d(-53, 30, Math.toRadians(90)), Math.toRadians(1))

                    .build();

            Actions.runBlocking(new ParallelAction(path, telemetryAction()));
        }
    }
}