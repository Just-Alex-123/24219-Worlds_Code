package org.firstinspires.ftc.teamcode.main;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

@Config
public class shooter_sub {

    // -------------------------------------------------------------------------
    // Hardware
    // -------------------------------------------------------------------------
    private final DcMotorEx fwL, fwR;
    private final Servo     gate;
    private final CRServo   cr;

    // -------------------------------------------------------------------------
    // PIDF Coefficients — tunable live on FTC Dashboard.
    // -------------------------------------------------------------------------
    public static double PIDF_P = 20.0;
    public static double PIDF_I = 1.5;
    public static double PIDF_D = 0.0;
    public static double PIDF_F = 13.5;

    // -------------------------------------------------------------------------
    // Goal positions — set once by Teleop after init via setGoal().
    //
    //   BLUE goal (default) : (72,  72)
    //   RED  goal           : (72, -72)
    // -------------------------------------------------------------------------
    private static final double BLUE_GOAL_X =  72.0;
    private static final double BLUE_GOAL_Y =  72.0;
    private static final double RED_GOAL_X  =  72.0;
    private static final double RED_GOAL_Y  = -72.0;

    private double GOAL_X = BLUE_GOAL_X;
    private double GOAL_Y = BLUE_GOAL_Y;

    // -------------------------------------------------------------------------
    // CR servo power values.
    // -------------------------------------------------------------------------
    public static double CR_FORWARD = 1.0;
    public static double CR_STOP    = 0.0;

    // -------------------------------------------------------------------------
    // DATA POINTS  —  Distance (inches) → Flywheel Velocity (ticks/sec)
    // Keep sorted SMALLEST → LARGEST distance (critical for interpolation).
    // -------------------------------------------------------------------------
    private static final double[][] DATA_POINTS = {
            // { distanceInches, velocityTicksPerSec }
            {  42.05, 1370 },   //  ~3.5 ft  (measured)
            {  52.97, 1405 },   //  ~4.4 ft  (measured)
            {  61.35, 1440 },   //  ~5.1 ft  (measured)
            {  68.18, 1470 },   //  ~5.7 ft  (measured)
            {  73.35, 1515 },   //  ~6.1 ft  (measured)
            {  78.54, 1570 },   //  ~6.5 ft  (measured)
            {  86.43, 1620 },   //  ~7.2 ft  (measured)
            {  95.00, 1669 },
            { 101.76, 1710 },   //  ~8.5 ft  (measured)
            {140, 2630}
//            { 142.00, 2090 },   //  ~11.8 ft (measured)
//            { 148.00, 2190 },   //  ~12.3 ft (measured)
//            { 155.81, 2390 },   //  ~13.0 ft (measured)
//            { 160.00, 2490 },   //  ~13.3 ft (measured)
    };

    // -------------------------------------------------------------------------
    // Velocity tolerance for isReady() check (ticks/sec).
    // -------------------------------------------------------------------------
    public static double VELOCITY_TOLERANCE = 50.0;

    // -------------------------------------------------------------------------
    // Runtime toggle state
    // -------------------------------------------------------------------------
    private boolean shooterEnabled = false;
    private boolean prevLeftBumper = false;

    // -------------------------------------------------------------------------
    // State exposed via getters for telemetry
    // -------------------------------------------------------------------------
    private double  targetVelocity = 0.0;
    private double  lastDistance   = 0.0;
    private double  lastDx         = 0.0;
    private double  lastDy         = 0.0;
    private boolean gateOpen       = false;
    private boolean isBlueGoal     = true;

    // -------------------------------------------------------------------------
    // Constructor
    // -------------------------------------------------------------------------
    public shooter_sub(HardwareMap hardwareMap) {
        fwL  = hardwareMap.get(DcMotorEx.class, "fwL");
        fwR  = hardwareMap.get(DcMotorEx.class, "fwR");
        gate = hardwareMap.get(Servo.class,   "gate");
        cr   = hardwareMap.get(CRServo.class, "cr");

        fwL.setDirection(DcMotorSimple.Direction.FORWARD);
        fwR.setDirection(DcMotorSimple.Direction.REVERSE);

        fwL.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        fwR.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        fwL.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        fwR.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        fwL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        fwR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        applyPIDF();

        gate.setPosition(0.49);

        cr.setPower(CR_STOP);
    }

    // -------------------------------------------------------------------------
    // Called once by Teleop after the init loop, before waitForStart().
    // -------------------------------------------------------------------------
    public void setGoal(boolean isBlue) {
        isBlueGoal = isBlue;
        if (isBlue) {
            GOAL_X = BLUE_GOAL_X;
            GOAL_Y = BLUE_GOAL_Y;
        } else {
            GOAL_X = RED_GOAL_X;
            GOAL_Y = RED_GOAL_Y;
        }
    }

    // -------------------------------------------------------------------------
    // Main update — call every loop from Teleop after waitForStart().
    // -------------------------------------------------------------------------
    public void update(boolean leftBumper, boolean gateButton, Pose2d robotPose) {

        // Shooter toggle — rising edge only
        if (leftBumper && !prevLeftBumper) {
            shooterEnabled = !shooterEnabled;
        }
        prevLeftBumper = leftBumper;

        // Gate + CR/
        gateOpen = gateButton;
        gate.setPosition(gateOpen ? 0.45 : 0.49);
        cr.setPower(gateOpen ? CR_FORWARD : CR_STOP);

        // Pythagorean distance to goal
        lastDx       = GOAL_X - robotPose.position.x;
        lastDy       = GOAL_Y - robotPose.position.y;
        lastDistance = Math.sqrt(lastDx * lastDx + lastDy * lastDy);

        if (shooterEnabled) {
            targetVelocity = interpolateVelocity(lastDistance);
            fwL.setVelocity(targetVelocity);
            fwR.setVelocity(targetVelocity);


        } else {
            targetVelocity = 0.0;
            fwL.setVelocity(0);
            fwR.setVelocity(0);
        }
    }

    // =========================================================================
    // Flywheel velocity interpolation
    // =========================================================================
    private double interpolateVelocity(double distanceInches) {
        if (distanceInches <= DATA_POINTS[0][0])
            return DATA_POINTS[0][1];

        if (distanceInches >= DATA_POINTS[DATA_POINTS.length - 1][0])
            return DATA_POINTS[DATA_POINTS.length - 1][1];

        for (int i = 0; i < DATA_POINTS.length - 1; i++) {
            double d0 = DATA_POINTS[i][0];
            double d1 = DATA_POINTS[i + 1][0];

            if (distanceInches >= d0 && distanceInches <= d1) {
                double v0 = DATA_POINTS[i][1];
                double v1 = DATA_POINTS[i + 1][1];
                double t  = (distanceInches - d0) / (d1 - d0);
                return v0 + t * (v1 - v0);
            }
        }

        return 0.0;
    }

    // =========================================================================
    // PIDF — applied once at init
    // =========================================================================
    private void applyPIDF() {
        PIDFCoefficients pidf = new PIDFCoefficients(PIDF_P, PIDF_I, PIDF_D, PIDF_F);
        fwL.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
        fwR.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
    }

    // =========================================================================
    // Getters
    // =========================================================================
    public double  getLeftVelocity()   { return fwL.getVelocity(); }
    public double  getRightVelocity()  { return fwR.getVelocity(); }
    public double  getTargetVelocity() { return targetVelocity; }
    public double  getDistance()       { return lastDistance; }
    public double  getDx()             { return lastDx; }
    public double  getDy()             { return lastDy; }
    public boolean isEnabled()         { return shooterEnabled; }
    public boolean isGateOpen()        { return gateOpen; }
    public boolean isBlueGoal()        { return isBlueGoal; }
    public String  getSelectedGoal()   { return isBlueGoal ? "BLUE (72, 72)" : "RED (72, -72)"; }

    public boolean isReady() {
        if (!shooterEnabled || targetVelocity == 0) return false;
        return Math.abs(fwL.getVelocity() - targetVelocity) < VELOCITY_TOLERANCE
                && Math.abs(fwR.getVelocity() - targetVelocity) < VELOCITY_TOLERANCE;
    }
}