    package org.firstinspires.ftc.teamcode.main;

    import com.acmerobotics.dashboard.config.Config;
    import com.acmerobotics.roadrunner.Pose2d;
    import com.qualcomm.robotcore.hardware.DcMotor;
    import com.qualcomm.robotcore.hardware.DcMotorEx;
    import com.qualcomm.robotcore.hardware.HardwareMap;

    @Config
    public class turret_sub {

        private static class PIDF {
            private double kP, kI, kD, kF;
            private double lastError = 0, integral = 0;
            private double feedForward = 0;

            public PIDF(double kP, double kI, double kD, double kF) {
                this.kP = kP;
                this.kI = kI;
                this.kD = kD;
                this.kF = kF;
            }

            public void setCoefficients(double kP, double kI, double kD, double kF) {
                this.kP = kP;
                this.kI = kI;
                this.kD = kD;
                this.kF = kF;
            }

            public void updateError(double error) {
                integral += error;
                lastError = error;
            }

            public void updateFeedForwardInput(double ff) {
                feedForward = ff;
            }

            public double run() {
                return kP * lastError + kI * integral + kD * lastError + kF * feedForward;
            }
        }

        private double error = 0;
        public double power = 0;
        private double manualPower = 0, currentPosition;
        public static double rpt = 0.00268785;
        public static boolean tuning = false;

        public final DcMotorEx m;
        private final PIDF p, s;
        private double t = 0;
        public static double pidfSwitch = 60;
        public static double kp = 1.5, kf = 0.05, kd = 0.005;
        public static double sp = 0.5, sf = 0.03,  sd = 0.001;

        public static boolean on = false, manual = false;

        public Pose2d goalPose = new Pose2d(72, 72, 0);
        private boolean isBlueGoal = true;

        public turret_sub(HardwareMap hardwareMap) {
            m = hardwareMap.get(DcMotorEx.class, "turret");
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            setPowerZero();
            t = 0;
            power = 0;

            p = new PIDF(kp, 0, kd, kf);
            s = new PIDF(sp, 0, sd, sf);
        }

        public void setGoal(boolean isBlue) {
            isBlueGoal = isBlue;
            goalPose = isBlue
                    ? new Pose2d(72,  72, 0)
                    : new Pose2d(72, -72, 0);
        }

        public boolean isBlueGoal() {
            return isBlueGoal;
        }

        public void setTurretTarget(double ticks) {
            t = ticks;
        }

        public double getTurretTarget() {
            return t;
        }

        public double getTurret() {
            return currentPosition;
        }

        public void periodic() {
            if (on) {
                currentPosition = m.getCurrentPosition();

                if (manual) {
                    m.setPower(manualPower);
                    return;
                }

                if (tuning) {
                    p.setCoefficients(kp, 0, kd, kf);
                    s.setCoefficients(sp, 0, sd, sf);
                }

                error = getTurretTarget() - getTurret();
                double errorInRadians = error * rpt;

                if (Math.abs(error) > pidfSwitch) {
                    p.updateError(errorInRadians);
                    p.updateFeedForwardInput(Math.signum(errorInRadians));
                    power = p.run();
                } else {
                    s.updateError(errorInRadians);
                    s.updateFeedForwardInput(Math.signum(errorInRadians));
                    power = s.run();
                }

                m.setPower(power);

            } else {
                m.setPower(0);
            }
        }

        public void manual(double power) {
            manual = true;
            manualPower = power;
        }

        public void automatic() {
            manual = false;
        }

        public void on()  { on = true; }
        public void off() { on = false; }

        public double getYaw() {
            return normalizeAngle(currentPosition * rpt);
        }

        public void setYaw(double radians) {
            radians = normalizeAngle(radians);
            t = radians / rpt;
        }

        public void addYaw(double radians) {
            setYaw(getYaw() + radians);
        }

        public void face(Pose2d targetPose, Pose2d robotPose) {
            double angleToTarget = Math.atan2(
                    targetPose.position.y - robotPose.position.y,
                    targetPose.position.x - robotPose.position.x
            );
            double robotAngleDiff = normalizeAngle(angleToTarget - robotPose.heading.toDouble());
            robotAngleDiff = Math.max(-Math.PI / 2, Math.min(Math.toRadians(135), robotAngleDiff));
            t = robotAngleDiff / rpt;
        }

        public void resetTurret() {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            t = 0;
        }

        public void telemetry(Pose2d robotPose, org.firstinspires.ftc.robotcore.external.Telemetry telemetry) {
        }

        public static double normalizeAngle(double angleRadians) {
            double angle = angleRadians % (Math.PI * 2D);
            if (angle <= -Math.PI) angle += Math.PI * 2D;
            if (angle > Math.PI)   angle -= Math.PI * 2D;
            return angle;
        }

        public double getError()  { return error; }
        public boolean isReady()  { return Math.abs(error) < 20; }

        public void setPowerZero() {
            m.setPower(0);
        }
    }