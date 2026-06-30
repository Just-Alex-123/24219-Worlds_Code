package org.firstinspires.ftc.teamcode.testcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.MecanumDrive;

@TeleOp
public class turret_tracking extends LinearOpMode {

    // -------------------------------------------------------
    // HARDWARE
    // -------------------------------------------------------
    DcMotorEx turretMotor;
    MecanumDrive drive;

    // -------------------------------------------------------
    // CONSTANTS — FILL THESE IN
    // -------------------------------------------------------

    // TODO: Set this after testing. Run the turret 1 full mechanical revolution
    // and read the encoder count. Then multiply by gear ratio (4).
    // Formula: TICKS_PER_REV_OF_MOTOR * GEAR_RATIO
    static final double TICKS_PER_REV = 2150.8; // e.g. 537.7 * 4 = 2150.8 for GoBILDA 5202

    // Degrees per encoder tick
    static final double DEGREES_PER_TICK = 360.0 / TICKS_PER_REV;
    static final double TICKS_PER_DEGREE = TICKS_PER_REV / 360.0;

    // TODO: Set your turret's physical hard stop limits in degrees
    // 0 = forward on robot. Positive = counterclockwise, Negative = clockwise (or flip as needed)
    static final double TURRET_MIN_DEGREES = -180.0;
    static final double TURRET_MAX_DEGREES =  180.0;

    // Target field coordinate (the goal/hub you're aiming at), in inches
    static final double TARGET_X = 72.0;
    static final double TARGET_Y = 72.0;

    // -------------------------------------------------------
    // PIDF CONSTANTS — TUNE THESE
    // -------------------------------------------------------
    // TODO: Start with kP = 0.01, rest at 0. Increase kP until it tracks
    // without oscillating, then add kD to dampen.
    static final double kP = 0.035;
    static final double kI = 0.002;
    static final double kD = 0.002;
    static final double kF = 0.0;  // Feed-forward, usually 0 for turrets

    // -------------------------------------------------------
    // PIDF STATE
    // -------------------------------------------------------
    private double integralSum  = 0;
    private double lastError    = 0;
    private double lastTimeMs   = 0;

    // -------------------------------------------------------
    // TURRET ZERO OFFSET
    // This stores where the turret "zero" is relative to the robot heading.
    // TODO: If your turret's 0 faces FORWARD on the robot, leave this as 0.
    // If it faces sideways, set to 90 or -90.
    // -------------------------------------------------------
    static final double TURRET_ZERO_OFFSET_DEGREES = 0.0;

    @Override
    public void runOpMode() {

        // --- Init hardware ---
        turretMotor = hardwareMap.get(DcMotorEx.class, "turret");
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // We handle PIDF manually
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // TODO: If the turret moves the wrong direction, change to true
        turretMotor.setDirection(DcMotorEx.Direction.FORWARD);

        // Init Road Runner drive with PinpointLocalizer
        drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));


        telemetry.addLine("Ready. Press Play.");
        telemetry.update();
        waitForStart();

        lastTimeMs = System.currentTimeMillis();

        while (opModeIsActive()) {

            // -----------------------------------------------
            // 1. UPDATE ODOMETRY
            // -----------------------------------------------
            drive.updatePoseEstimate();
            Pose2d robotPose = drive.localizer.getPose();

            double robotX       = robotPose.position.x;
            double robotY       = robotPose.position.y;
            double robotHeading = Math.toDegrees(robotPose.heading.toDouble());

            // -----------------------------------------------
            // 2. FIND TARGET ANGLE (field-relative)
            // Using atan2 with your whiteboard formula: (72-y, 72-x)
            // -----------------------------------------------
            double dx = TARGET_X - robotX;
            double dy = TARGET_Y - robotY;
            double targetAngleFieldDeg = Math.toDegrees(Math.atan2(dy, dx));

            // -----------------------------------------------
            // 3. CONVERT TO ROBOT-RELATIVE ANGLE
            // How much does the turret need to face, relative to robot front?
            // -----------------------------------------------
            double targetAngleRobotDeg = targetAngleFieldDeg - robotHeading - TURRET_ZERO_OFFSET_DEGREES;

            // Normalize to -180 to +180
            targetAngleRobotDeg = normalizeAngle(targetAngleRobotDeg);

            // -----------------------------------------------
            // 4. GET CURRENT TURRET ANGLE FROM ENCODER
            // -----------------------------------------------
            double currentTurretDeg = turretMotor.getCurrentPosition() * DEGREES_PER_TICK;

            // -----------------------------------------------
            // 5. CLAMP TARGET TO PHYSICAL LIMITS
            // -----------------------------------------------
            double clampedTarget = Math.max(TURRET_MIN_DEGREES,
                    Math.min(TURRET_MAX_DEGREES, targetAngleRobotDeg));

            // -----------------------------------------------
            // 6. PIDF CONTROL
            // -----------------------------------------------
            double error = clampedTarget - currentTurretDeg;
            double turretPower = calculatePIDF(error);

            // Safety clamp on motor power
            turretPower = Math.max(-1.0, Math.min(1.0, turretPower));

            turretMotor.setPower(turretPower);

            // -----------------------------------------------
            // DRIVER OVERRIDE — Hold right bumper to manually
            // control turret with right stick X instead of auto-tracking
            // -----------------------------------------------
            if (gamepad1.right_bumper) {
                double manualPower = -gamepad1.right_stick_x; // TODO: flip sign if reversed
                turretMotor.setPower(manualPower * 0.5); // Half speed for manual
            }

            // -----------------------------------------------
            // TELEMETRY — useful for tuning
            // -----------------------------------------------
            telemetry.addData("Robot X",             "%.2f", robotX);
            telemetry.addData("Robot Y",             "%.2f", robotY);
            telemetry.addData("Robot Heading (deg)", "%.2f", robotHeading);
            telemetry.addData("Target Angle Field",  "%.2f", targetAngleFieldDeg);
            telemetry.addData("Target Angle Robot",  "%.2f", targetAngleRobotDeg);
            telemetry.addData("Clamped Target",      "%.2f", clampedTarget);
            telemetry.addData("Current Turret Deg",  "%.2f", currentTurretDeg);
            telemetry.addData("Error",               "%.2f", error);
            telemetry.addData("Motor Power",         "%.3f", turretPower);
            telemetry.addData("Encoder Ticks",       turretMotor.getCurrentPosition());
            telemetry.update();
        }

        turretMotor.setPower(0);
    }

    // -------------------------------------------------------
    // PIDF CALCULATOR
    // -------------------------------------------------------
    private double calculatePIDF(double error) {
        double currentTimeMs = System.currentTimeMillis();
        double deltaTime     = (currentTimeMs - lastTimeMs) / 1000.0; // convert to seconds
        lastTimeMs           = currentTimeMs;

        // Prevent division by zero on first loop
        if (deltaTime == 0) return 0;

        // Proportional
        double P = kP * error;

        // Integral (with windup guard)
        integralSum += error * deltaTime;
        if (kI != 0) integralSum = Math.max(-1.0 / kI, Math.min(1.0 / kI, integralSum));
        double I = kI * integralSum;

        // Derivative
        double errorRate = (error - lastError) / deltaTime;
        double D         = kD * errorRate;
        lastError        = error;

        // Feed-forward
        double F = kF;

        return P + I + D + F;
    }

    // -------------------------------------------------------
    // NORMALIZE ANGLE to -180 to +180
    // -------------------------------------------------------
    private double normalizeAngle(double angle) {
        while (angle > 180)  angle -= 360;
        while (angle < -180) angle += 360;
        return angle;
    }
}