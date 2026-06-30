package org.firstinspires.ftc.teamcode.testcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import com.qualcomm.hardware.rev.RevColorSensorV3;

@TeleOp
public class color_sensor extends LinearOpMode {

    // Hardware declarations
    private RevColorSensorV3 csR;
    private Servo rgb;

    // Distance threshold in centimeters
    private static final double DETECTION_THRESHOLD_CM = 5.3;

    // Blinkin LED pattern positions (servo positions for REV Blinkin LED Driver)
    // These values correspond to REV Blinkin patterns — adjust if using a different RGB servo/controller
    private static final double LED_YELLOW  = 0.45;  // Solid Yellow on REV Blinkin
    private static final double LED_OFF     = 0;   // Off / Black on REV Blinkin

    @Override
    public void runOpMode() {

        // --- Hardware Map Initialization ---
        csR = hardwareMap.get(RevColorSensorV3.class, "csR");
        rgb = hardwareMap.get(Servo.class, "rgb");

        // Enable the LED on the color sensor so it can detect proximity/color
        csR.enableLed(true);

        telemetry.addData("Status", "Initialized");
        telemetry.addData(">> Waiting for Start", "");
        telemetry.update();

        waitForStart();

        // --- Main Loop ---
        while (opModeIsActive()) {

            // Read distance from the Rev Color Sensor V3 in centimeters
            double distanceCm = csR.getDistance(DistanceUnit.CM);

            // Check if an object is within 5 cm
            boolean objectDetected = distanceCm <= DETECTION_THRESHOLD_CM && distanceCm > 0;

            if (objectDetected) {
                // Set RGB indicator to Yellow
                rgb.setPosition(LED_YELLOW);
            } else {
                // Turn off the RGB indicator when nothing is detected
                rgb.setPosition(LED_OFF);
            }

            // --- Telemetry ---
            telemetry.addData("=== Color Sensor ===", "");
            telemetry.addData("Distance (cm)",    "%.2f cm", distanceCm);
            telemetry.addData("Object Detected",  objectDetected ? "YES — within 5 cm!" : "No");
            telemetry.addData("", "");
            telemetry.addData("=== RGB Indicator ===", "");
            telemetry.addData("LED State",         objectDetected ? "YELLOW" : "OFF");
            telemetry.addData("Servo Position",    "%.2f", rgb.getPosition());
            telemetry.addData("", "");
            telemetry.addData("=== Raw Color Readings ===", "");
            telemetry.addData("Red",               csR.red());
            telemetry.addData("Green",             csR.green());
            telemetry.addData("Blue",              csR.blue());
            telemetry.addData("Alpha",             csR.alpha());
            telemetry.update();
        }

        // Clean up — turn off LED and set indicator off when OpMode ends
        csR.enableLed(false);
        rgb.setPosition(LED_OFF);
    }
}