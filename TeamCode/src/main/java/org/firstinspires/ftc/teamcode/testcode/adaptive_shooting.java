package org.firstinspires.ftc.teamcode.testcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.main.intake_sub;

@Config
@TeleOp
public class adaptive_shooting extends LinearOpMode {

    // -------------------------------------------------------------------------
    // Hardware
    // -------------------------------------------------------------------------
    private DcMotorEx fwL;
    private DcMotorEx fwR;
    private MecanumDrive drive;
    private intake_sub intake;
    private Servo gate;

    // -------------------------------------------------------------------------
    // PIDF Coefficients
    // -------------------------------------------------------------------------
    public static double PIDF_P = 40.0;
    public static double PIDF_I = 15.0;
    public static double PIDF_D = 0.0;
    public static double PIDF_F = 13.5;

    // -------------------------------------------------------------------------
    // Goal position on the field (inches).
    // -------------------------------------------------------------------------
    public static double GOAL_X = 72.0;
    public static double GOAL_Y = 72.0;

    // -------------------------------------------------------------------------
    // DASHBOARD VELOCITY OVERRIDE
    //
    // Set OVERRIDE_VELOCITY = true on Dashboard to bypass interpolation and
    // run at MANUAL_VELOCITY instead. Use this to collect new data points:
    //   1. Park at a known distance (check "Distance (in)" telemetry).
    //   2. Adjust MANUAL_VELOCITY until shots land consistently.
    //   3. Add that { distance, velocity } pair to DATA_POINTS below.
    //   4. Set OVERRIDE_VELOCITY = false when done.
    // -------------------------------------------------------------------------
    public static boolean OVERRIDE_VELOCITY = false;
    public static double  MANUAL_VELOCITY   = 0.0;

    // -------------------------------------------------------------------------
    // DATA POINTS  —  Distance (inches) → Flywheel Velocity (ticks/sec)
    //
    // These are your measured, real-world shooting data points.
    // Between any two adjacent points, velocity is linearly interpolated —
    // meaning the code smoothly estimates the correct velocity for distances
    // you haven't explicitly measured, rather than snapping between brackets.
    //
    // Rules:
    //   • Keep sorted SMALLEST → LARGEST distance (critical for interpolation).
    //   • Add more points anywhere you notice inaccuracy — more points = better fit.
    //   • Outside the range (below min or above max), the code clamps to the
    //     nearest endpoint velocity rather than extrapolating into the unknown.
    // -------------------------------------------------------------------------
    private static final double[][] DATA_POINTS = {
            // { distanceInches, velocityTicksPerSec }
            {101, 1760}
    };

    // -------------------------------------------------------------------------
    // Velocity tolerance for "shooter ready" indicator (ticks/sec).
    // -------------------------------------------------------------------------
    public static double VELOCITY_TOLERANCE = 50.0;

    // -------------------------------------------------------------------------
    // Runtime state
    // -------------------------------------------------------------------------
    private boolean shooterEnabled = false;
    private double  targetVelocity = 0.0;

    // -------------------------------------------------------------------------
    // Main OpMode
    // -------------------------------------------------------------------------
    @Override
    public void runOpMode() {

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        drive  = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
        intake = new intake_sub(hardwareMap);

        fwL = hardwareMap.get(DcMotorEx.class, "fwL");
        fwR = hardwareMap.get(DcMotorEx.class, "fwR");
        gate = hardwareMap.get(Servo.class, "gate");

        fwL.setDirection(DcMotorSimple.Direction.FORWARD);
        fwR.setDirection(DcMotorSimple.Direction.REVERSE);

        fwL.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        fwR.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        fwL.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        fwR.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        fwL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        fwR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        applyPIDF();

        telemetry.addLine("adaptive_shooting ready. Press START.");
        telemetry.update();
        waitForStart();

        // =====================================================================
        // Main loop
        // =====================================================================
        while (opModeIsActive()) {

            // 1. Tick the Pinpoint localizer.
            drive.updatePoseEstimate();

            // 2. Read robot position (inches).
            Pose2d robotPose = drive.localizer.getPose();
            double robotX    = robotPose.position.x;
            double robotY    = robotPose.position.y;

            // 3. Pythagorean distance to the goal.
            //      dx = GOAL_X - robotX   (horizontal leg)
            //      dy = GOAL_Y - robotY   (vertical leg)
            //      distance = √(dx² + dy²) (hypotenuse)
            double dx       = GOAL_X - robotX;
            double dy       = GOAL_Y - robotY;
            double distance = Math.sqrt(dx * dx + dy * dy);

            // 4. Resolve target velocity.
            if (OVERRIDE_VELOCITY) {
                targetVelocity = MANUAL_VELOCITY;
            } else {
                targetVelocity = interpolateVelocity(distance);
            }

            // 5. Gamepad: right bumper ON, left bumper OFF.
            if (gamepad1.right_bumper) {
                shooterEnabled = true;
            } else if (gamepad1.left_bumper) {
                shooterEnabled = false;
            }

            // 6. Drive flywheels.
            if (shooterEnabled) {
                setFlywheelVelocity(targetVelocity);
            } else {
                stopFlywheels();
            }

            intake.update(gamepad1.left_trigger > 0.5);
            if (gamepad1.y){
                gate.setPosition(0.45);
            } else {
                gate.setPosition(0.5);
            }
            // Telemetry
            double leftVel  = fwL.getVelocity();
            double rightVel = fwR.getVelocity();

            telemetry.addLine("=== ADAPTIVE SHOOTER ===");
            telemetry.addData("Shooter",         shooterEnabled ? "ON" : "OFF");
            telemetry.addData("Velocity Source", OVERRIDE_VELOCITY ? "DASHBOARD OVERRIDE" : "INTERPOLATED");
            telemetry.addData("Robot X (in)",    String.format("%.2f", robotX));
            telemetry.addData("Robot Y (in)",    String.format("%.2f", robotY));
            telemetry.addData("Distance (in)",   String.format("%.2f", distance));
            telemetry.addData("Target Velocity", String.format("%.0f ticks/s", targetVelocity));
            telemetry.addData("fwL Velocity",    String.format("%.0f ticks/s", leftVel));
            telemetry.addData("fwR Velocity",    String.format("%.0f ticks/s", rightVel));
            telemetry.addData("fwL Error",       String.format("%.0f ticks/s", targetVelocity - leftVel));
            telemetry.addData("fwR Error",       String.format("%.0f ticks/s", targetVelocity - rightVel));
            telemetry.addData("PIDF",            String.format("P%.1f I%.1f D%.1f F%.1f", PIDF_P, PIDF_I, PIDF_D, PIDF_F));
            telemetry.addData("Shooter Ready",   isShooterReady(leftVel, rightVel) ? "✓ YES" : "✗ Spinning up...");
            telemetry.addLine();
            telemetry.addLine("Right Bumper → ON  |  Left Bumper → OFF");
            telemetry.addLine("Dashboard: Toggle OVERRIDE_VELOCITY, adjust MANUAL_VELOCITY");
            telemetry.update();
        }

        stopFlywheels();
    }

    // =========================================================================
    // Linear interpolation between data points.
    //
    // For a given distance, finds the two nearest data points that bracket it
    // and draws a straight line between them to estimate the velocity.
    //
    // Example — if your data points are:
    //   { 101.76, 1750 }  and  { 142.00, 2050 }
    // and the robot is at 121.88 inches (exactly halfway), the result is:
    //   1750 + (121.88 - 101.76) / (142.00 - 101.76) * (2050 - 1750)
    //   = 1750 + 0.5 * 300
    //   = 1900  ticks/sec
    //
    // If distance is below the smallest data point → clamps to its velocity.
    // If distance is above the largest data point  → clamps to its velocity.
    // =========================================================================
    private double interpolateVelocity(double distanceInches) {
        // Below the minimum measured distance — clamp to first point's velocity.
        if (distanceInches <= DATA_POINTS[0][0]) {
            return DATA_POINTS[0][1];
        }

        // Above the maximum measured distance — clamp to last point's velocity.
        if (distanceInches >= DATA_POINTS[DATA_POINTS.length - 1][0]) {
            return DATA_POINTS[DATA_POINTS.length - 1][1];
        }

        // Find the two data points that bracket the current distance.
        for (int i = 0; i < DATA_POINTS.length - 1; i++) {
            double d0 = DATA_POINTS[i][0];     // lower distance bound
            double d1 = DATA_POINTS[i + 1][0]; // upper distance bound

            if (distanceInches >= d0 && distanceInches <= d1) {
                double v0 = DATA_POINTS[i][1];       // velocity at lower bound
                double v1 = DATA_POINTS[i + 1][1];   // velocity at upper bound

                // How far between the two points are we? (0.0 = at d0, 1.0 = at d1)
                double t = (distanceInches - d0) / (d1 - d0);

                // Linear interpolation: v0 + t * (v1 - v0)
                return v0 + t * (v1 - v0);
            }
        }

        // Should never reach here given the clamp checks above.
        return 0.0;
    }

    // =========================================================================
    // PIDF
    // =========================================================================
    private void applyPIDF() {
        PIDFCoefficients pidf = new PIDFCoefficients(PIDF_P, PIDF_I, PIDF_D, PIDF_F);
        fwL.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
        fwR.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
    }

    // =========================================================================
    // Motor helpers
    // =========================================================================
    private void setFlywheelVelocity(double velocityTicksPerSec) {
        fwL.setVelocity(velocityTicksPerSec);
        fwR.setVelocity(velocityTicksPerSec);
    }

    private void stopFlywheels() {
        fwL.setVelocity(0);
        fwR.setVelocity(0);
    }

    private boolean isShooterReady(double leftVel, double rightVel) {
        if (!shooterEnabled || targetVelocity == 0) return false;
        return Math.abs(leftVel  - targetVelocity) < VELOCITY_TOLERANCE
                && Math.abs(rightVel - targetVelocity) < VELOCITY_TOLERANCE;
    }
}