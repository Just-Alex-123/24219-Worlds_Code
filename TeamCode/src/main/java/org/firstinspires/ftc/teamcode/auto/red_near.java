package org.firstinspires.ftc.teamcode.auto;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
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
import org.firstinspires.ftc.teamcode.MecanumDrive;

@Autonomous
public class red_near extends LinearOpMode {

    // Flywheel PIDF Constants (Keep these, they work!)
    public static double PIDF_P = 20;
    public static double PIDF_I = 2;
    public static double PIDF_D = 0.0;
    public static double PIDF_F = 13.5;


    private Servo gate, hood;
    private DcMotorEx fwL, fwR, turret;
    private DcMotor intake;
    private CRServo cr;

    public Action fw_run(double velocity) {
        return new InstantAction(() -> {
            fwL.setVelocity(velocity);
            fwR.setVelocity(velocity);
        });
    }

    public Action t_turn(double targetPosition, double power) {
        return new InstantAction(() -> {
            turret.setTargetPosition((int) targetPosition);
            turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            turret.setPower(power); // This power acts as the speed limit for the move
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

    @Override
    public void runOpMode() throws InterruptedException {
        // --- Hardware Mapping ---
        fwL = hardwareMap.get(DcMotorEx.class, "fwL");
        fwR = hardwareMap.get(DcMotorEx.class, "fwR");
        gate = hardwareMap.get(Servo.class, "gate");
        hood = hardwareMap.get(Servo.class, "hood");
        turret = hardwareMap.get(DcMotorEx.class, "turret");
        intake = hardwareMap.get(DcMotor.class, "intake");
        cr = hardwareMap.get(CRServo.class, "cr");


        // --- Flywheel PIDF Configuration ---
        fwL.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        fwR.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        fwL.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        fwR.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        PIDFCoefficients pidf = new PIDFCoefficients(PIDF_P, PIDF_I, PIDF_D, PIDF_F);
        fwL.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
        fwR.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);

        fwL.setDirection(DcMotorSimple.Direction.FORWARD);
        fwR.setDirection(DcMotorSimple.Direction.REVERSE);

        // --- Turret Configuration (Option 1: Default Internal PID) ---
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setTargetPosition(0);
        turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        // Note: We are NOT calling setPIDFCoefficients here to avoid the error.

        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        Pose2d beginPose = new Pose2d(new Vector2d(49, -53), Math.toRadians(-50));
        MecanumDrive drive = new MecanumDrive(hardwareMap, beginPose);
        gate.setPosition(0.5);
        hood.setPosition(0.6);
        waitForStart();

        if (opModeIsActive()) {
            Action path = drive.actionBuilder(beginPose)
                    .stopAndAdd(intake_mode(1))
                    .stopAndAdd(gate_mode(false))
                    .stopAndAdd(fw_run(1650))
                    .splineToLinearHeading(new Pose2d(9, 0, Math.toRadians(-40)), Math.toRadians(1))
                    .stopAndAdd(gate_mode(true))
//                    .stopAndAdd(intake_mode(1))
                    .waitSeconds(1.1)
                    .stopAndAdd(gate_mode(false))
                    .splineToLinearHeading(new Pose2d(-14, -10, Math.toRadians(-90)), Math.toRadians(1))
                    .splineToLinearHeading(new Pose2d(-14, -60, Math.toRadians(-90)), Math.toRadians(1))
                    .splineToLinearHeading(new Pose2d(-14, -30, Math.toRadians(-90)), Math.toRadians(1))
                    .splineToLinearHeading(new Pose2d(10, 0, Math.toRadians(-90)), Math.toRadians(1))
                    .stopAndAdd(t_turn(315, .8))
                    .waitSeconds(0.2)
//                    .stopAndAdd(intake_mode(0.75))
                    .stopAndAdd(gate_mode(true))
//                    .stopAndAdd(intake_mode(1))
                    .waitSeconds(1.1)
                    .stopAndAdd(gate_mode(false))
                    .splineToLinearHeading(new Pose2d(-15, -62, Math.toRadians(-40)), Math.toRadians(1))
                    .waitSeconds(0.025)
                    .splineToLinearHeading(new Pose2d(-33, -65, Math.toRadians(-40)), Math.toRadians(1))
                    .waitSeconds(0.3)
                    .splineToLinearHeading(new Pose2d(5, 0, Math.toRadians(-90)), Math.toRadians(1))
//                    .stopAndAdd(intake_mode(0.75))
                    .stopAndAdd(gate_mode(true))
//                    .stopAndAdd(intake_mode(1))
                    .waitSeconds(1.1)
                    .stopAndAdd(gate_mode(false))

                    .splineToLinearHeading(new Pose2d(-15, -62, Math.toRadians(-40)), Math.toRadians(1))
                    .waitSeconds(0.025)
                    .splineToLinearHeading(new Pose2d(-33, -65, Math.toRadians(-40)), Math.toRadians(1))
                    .waitSeconds(0.3)
                    .stopAndAdd(t_turn(0, 0.8))
                    .splineToLinearHeading(new Pose2d(5, 0, Math.toRadians(-45)), Math.toRadians(1))
//                    .stopAndAdd(intake_mode(0.75))
                    .stopAndAdd(gate_mode(true))
//                    .stopAndAdd(intake_mode(1))
                    .waitSeconds(1.1)
                    .stopAndAdd(gate_mode(false))
                    .splineToLinearHeading(new Pose2d(24, -55, Math.toRadians(-90)), Math.toRadians(1))
                    .splineToLinearHeading(new Pose2d(24, 5, Math.toRadians(-90)), Math.toRadians(1))
//                    .stopAndAdd(intake_mode(0.75))
                    .stopAndAdd(gate_mode(true))
//                    .stopAndAdd(intake_mode(1))
                    .waitSeconds(1.1)
                    .stopAndAdd(gate_mode(false))
                    .build();
            Actions.runBlocking(new SequentialAction(path));
        }
    }
}