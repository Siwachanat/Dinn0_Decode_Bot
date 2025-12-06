package org.firstinspires.ftc.teamcode.teleop;

import static java.lang.Math.abs;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.SparkFunOTOSDrive;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;

@TeleOp(name = "BLUE_TELEOP", group = "TeleOp")
public class BLUE_TELEOP extends LinearOpMode {

    // ===== Hardware =====
    private Servo hood, light, Flap, turret;
    private CRServo intake;
    private DcMotor midtake, tsubaki1, tsubaki2;
    private DcMotorEx shoot;

    Limelight3A limelight;

    // ===== Shooter Params =====
    private static final double SHOOTER_CPR = 28.0;
    private static final double TARGET_75 = 3200;
    private static final double READY_TOL_RPM = 100.0;
    private static final double READY_DWELL_S = 0.12;

    // ===== Feedforward =====
    private static final double kS = 0.12;
    private static final double kV = 1.24;

    // ===== PID =====
    private static final double KP_NEAR = 0.0012;
    private static final double KD_NEAR = 0.0019;
    private static final double KP_FAR  = 0.0025;
    private static final double KD_FAR  = 0.0026;
    private static final double KI      = 0.00008;

    private static final double NEAR_BAND_RPM = 120.0;
    private static final double I_ZONE_RPM = 500.0;
    private static final double I_MAX = 0.25 / KI;

    // ===== Spin-Up Assist =====
    private static final double REC_ERR_THRESH = 360.0;
    private static final double REC_ERR_RELEASE = 160.0;
    private static final double REC_MAX_BOOST = 0.36;
    private static final double REC_BOOST_TIME_S = 0.30;

    // ===== Downshift Brake =====
    private static final double DECEL_PULSE_POWER = -0.30;
    private static final double DECEL_PULSE_TIME_S = 0.12;

    // ===== Overshoot Brake =====
    private static final double OVERSHOOT_START = 150.0;
    private static final double OVERSHOOT_MAX_BRAKE = -0.35;

    // ===== Smoothing =====
    private static final double RPM_ALPHA = 0.38;

    // ===== Runtime =====
    private boolean shooterRun = false;
    private boolean ready = false;
    private boolean recovering = false;
    private boolean decelPulsing = false;

    private double targetRPM = 0.0;
    private double prevTarget = 0.0;

    private double integral = 0.0;
    private double lastErr = 0.0;
    private long lastTime = 0L;

    private boolean firstLoop = true;
    private double smoothedRPM = 0.0;

    private final ElapsedTime readyTimer = new ElapsedTime();
    private final ElapsedTime recTimer = new ElapsedTime();
    private final ElapsedTime decelTimer = new ElapsedTime();

    // ===== Turret Align =====
    private boolean turretAlign = true;
    private double turretLastPosition = 0.5;

    @Override
    public void runOpMode() throws InterruptedException {

        // Map hardware
        midtake = hardwareMap.get(DcMotor.class, "Sh2");
        tsubaki1 = hardwareMap.get(DcMotor.class, "tsubaki1");
        tsubaki2 = hardwareMap.get(DcMotor.class, "tsubaki2");
        shoot = hardwareMap.get(DcMotorEx.class, "Sh1");

        intake = hardwareMap.get(CRServo.class, "intake");
        hood = hardwareMap.get(Servo.class, "hood");
        light = hardwareMap.get(Servo.class, "light");
        Flap = hardwareMap.get(Servo.class, "Flap");
        turret = hardwareMap.get(Servo.class, "turret");

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        SparkFunOTOSDrive drive = new SparkFunOTOSDrive(hardwareMap, new Pose2d(0, 0, 0));

        shoot.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shoot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shoot.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        setLight(false);

        boolean alignRobot = true;
        double tx = 0, ta = 0;

        // Limelight
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(50);
        limelight.pipelineSwitch(0);
        limelight.start();

        turret.setPosition(0.5);
        turretLastPosition = 0.5;

        waitForStart();
        intake.setPower(1);
        midtake.setPower(1);
        lastTime = System.nanoTime();

        while (opModeIsActive()) {

            LLResult result = limelight.getLatestResult();
            tx = result.getTx();
            ta = result.getTa();

            // ===== Drive =====
            double spy = shapeInput(gamepad1.left_stick_y);
            double spx = shapeInput(gamepad1.left_stick_x);
            double spr = shapeTurn(gamepad1.right_stick_x);

            if (!alignRobot) {
                if (abs(tx) < 1.5) {
                    alignRobot = true;
                    spr = 0;
                } else {
                    if (abs(tx) > 10) spr = 0.3;
                    else if (abs(tx) > 5) spr = 0.15;
                    else spr = 0.1;
                    spr *= tx / abs(tx);
                }
            }

            drive.setDrivePowers(new PoseVelocity2d(new Vector2d(-spy, -spx), -spr));
            drive.updatePoseEstimate();

            // ===== GAMEPAD2.A = turret align + shooter auto TA RPM =====
            if (gamepad2.a) {
                turretAlign = false;

                prevTarget = targetRPM;
                targetRPM = rpmFromTa(ta);
                shooterRun = true;
                resetPidState();

                if (prevTarget > targetRPM) {
                    decelPulsing = true;
                    decelTimer.reset();
                }
            }

            // ===== Turret auto-align =====
            if (!turretAlign) {
                if (abs(tx) > 2) {
                    turretLastPosition += tx / 900.0;
                    turretLastPosition = Math.max(0, Math.min(1, turretLastPosition));
                    turret.setPosition(turretLastPosition);
                } else {
                    turretAlign = true;
                }
            }

            // Manual turret
            if (gamepad2.b) { turretLastPosition = 0.5; turret.setPosition(0.5); }
            if (gamepad2.y) { turretLastPosition = 0.0; turret.setPosition(0.0); }
            if (gamepad2.x) { turretLastPosition = 1.0; turret.setPosition(1.0); }

            // Lift\
            if (gamepad2.dpad_left) {
                turret.setPosition(0.25);
                turretLastPosition = 0.25;
            }
            if (gamepad2.dpad_right) {
                turret.setPosition(0.75);
                turretLastPosition = 0.75;

            }
            if (gamepad2.dpad_up) {
                turret.setPosition(0.5);
//                tsubaki1.setPower(1);
//                tsubaki2.setPower(0.86);
            }
            if (gamepad2.dpad_down) {
                turret.setPosition(0.5);
//                tsubaki1.setPower(-0.5);
//                tsubaki2.setPower(-0.5);
            }
            if (gamepad2.left_bumper) {
                intake.setPower(1);
                midtake.setPower(0);
//                tsubaki1.setPower(0);
//                tsubaki2.setPower(0);
            }
            if (gamepad2.right_bumper || gamepad1.dpad_left) {
                intake.setPower(1);
                midtake.setPower(1);
//                tsubaki1.setPower(0);
//                tsubaki2.setPower(0);
            }

            // Intake
            if (gamepad1.dpad_up) {
                midtake.setPower(1);
                new Thread(() -> {
                    try {
//                        Flap.setPosition(0.4);
//                        Thread.sleep(1000);
//                        Flap.setPosition(1);
//                        Thread.sleep(500);
//                        Flap.setPosition(0);
                        Flap.setPosition(0.55);
                        Thread.sleep(200);
                        Flap.setPosition(0);
                        Thread.sleep(200);
                        Flap.setPosition(0.55);
                        Thread.sleep(200);
                        Flap.setPosition(0);
                        Thread.sleep(200);
                        Flap.setPosition(1);
                        Thread.sleep(400);
                        Flap.setPosition(0);
                    } catch (InterruptedException e) {
                        e.printStackTrace();
                    }
                }).start();
            }
            if (gamepad1.dpad_down) {
                new Thread(() -> {
                    try {
                        midtake.setPower(1);
                        Thread.sleep(100);
                        Flap.setPosition(1);
                        Thread.sleep(400);
                        Flap.setPosition(0);
                        Thread.sleep(400);
                        Flap.setPosition(1);
                        Thread.sleep(400);
                        Flap.setPosition(0);
                        Thread.sleep(400);
                        Flap.setPosition(1);
                        Thread.sleep(400);
                        Flap.setPosition(0);
                    } catch (InterruptedException e) {
                        e.printStackTrace();
                    }
                }).start();
            }
            if (gamepad1.left_trigger  > 0.3) hood.setPosition(0);
            if (gamepad1.right_trigger > 0.3) hood.setPosition(0.9);


            if (gamepad1.y) alignRobot = false;

            // Far preset
            if (gamepad1.right_bumper) {
                prevTarget = targetRPM;
                targetRPM = TARGET_75;
                shooterRun = true;
                hood.setPosition(0.9);
                turretLastPosition = 0.3;
                turret.setPosition(0.3);
                resetPidState();
            }
            if (gamepad1.left_bumper) {
                prevTarget = targetRPM;
                targetRPM = 2100;   // <<< NEW VALUE YOU WANT
                shooterRun = true;

                // optional hood/turret positions (you can adjust)
                hood.setPosition(0);
                turretLastPosition = 0.5;
                turret.setPosition(0.5);

                resetPidState();

                if (prevTarget > targetRPM) {
                    decelPulsing = true;
                    decelTimer.reset();
                }
            }
            // ===== SHOOTER RPM MEASUREMENT =====
            double rpmRaw = Math.abs(ticksPerSecToRpm(shoot.getVelocity()));
            if (firstLoop) {
                smoothedRPM = rpmRaw;
                firstLoop = false;
            }
            smoothedRPM = RPM_ALPHA * rpmRaw + (1 - RPM_ALPHA) * smoothedRPM;

            double err = targetRPM - smoothedRPM;

            double percent = targetRPM / 6000.0;
            double baseFF = kS + kV * percent;
            baseFF *= 12.0 / getBatteryVoltage();

            if (shooterRun && decelPulsing && decelTimer.seconds() < DECEL_PULSE_TIME_S) {
                shoot.setPower(DECEL_PULSE_POWER);
            } else {
                if (decelPulsing) decelPulsing = false;

                if (shooterRun) {

                    double powerCmd = pidfCommand(err, targetRPM);

                    if (err > 0) {
                        double extra = 0.06 + Math.min(0.14, err / 1800.0);
                        double floor = Math.min(1.0, baseFF + extra);
                        if (powerCmd < floor) powerCmd = floor;
                    }

                    if (err < -OVERSHOOT_START) {
                        double overshoot = -err - OVERSHOOT_START;
                        double brake = -Math.min(0.08 + overshoot / 600.0, -OVERSHOOT_MAX_BRAKE);
                        if (Math.abs(err) < NEAR_BAND_RPM + 40) brake *= 0.6;
                        powerCmd = Math.max(brake, powerCmd);
                    }

                    powerCmd = Math.max(-1, Math.min(1, powerCmd));
                    shoot.setPower(powerCmd);
                }
            }

            // ===== LED READY =====
            boolean inWindow = shooterRun && Math.abs(err) <= READY_TOL_RPM;

            if (inWindow) {
                if (readyTimer.seconds() >= READY_DWELL_S) ready = true;
            } else {
                ready = false;
                readyTimer.reset();
            }

            setLight(ready);

            // ===== TELEMETRY =====
            telemetry.addData("tx", tx);
            telemetry.addData("ta", ta);
            telemetry.addData("Turret Pos", turretLastPosition);
            telemetry.addData("Target RPM", targetRPM);
            telemetry.addData("RPM", rpmRaw);
            telemetry.addData("Ready", ready);
            telemetry.update();

            TelemetryPacket pkt = new TelemetryPacket();
            FtcDashboard.getInstance().sendTelemetryPacket(pkt);
        }
    }

    // ===== TA → RPM mapping =====
    private double rpmFromTa(double ta) {
        if (ta <= 0.95) return 2850;
        else if (ta <= 1.0) return 2750;
        else if (ta <= 1.1) return 2700;
        else if (ta <= 1.2) return 2620;
        else if (ta <= 1.3) return 2500;
        else if (ta <= 1.4) return 2450;
        else if (ta <= 1.5) return 2360;
        else if (ta <= 1.7) return 2300;
        else if (ta <= 2.1) return 2270;
        else if (ta <= 2.3) return 2230;
        else if (ta <= 3.0) return 2180;
        else if (ta <= 4.0) return 2130;
        else if (ta <= 5.0) return 2070;
        else if (ta <= 5.5) return 2030;
        else if (ta <= 6.5) return 2000;
        else return 3200;
    }

    // ===== PIDF =====
    private double pidfCommand(double err, double targetRPM) {
        long now = System.nanoTime();
        double dt = (now - lastTime) / 1e9;
        lastTime = now;
        if (dt <= 0) dt = 1e-3;

        double KP = Math.abs(err) > NEAR_BAND_RPM ? KP_FAR : KP_NEAR;
        double KD = Math.abs(err) > NEAR_BAND_RPM ? KD_FAR : KD_NEAR;

        if (Math.abs(err) < I_ZONE_RPM) {
            integral += err * dt;
            integral = Math.max(-I_MAX, Math.min(I_MAX, integral));
        } else {
            integral = 0;
        }

        double deriv = (err - lastErr) / dt;
        lastErr = err;

        double percent = targetRPM / 6000.0;
        double baseFF = (kS + kV * percent) * (12.0 / getBatteryVoltage());

        if (!recovering && err > REC_ERR_THRESH) {
            recovering = true;
            recTimer.reset();
        }
        if (recovering && err < REC_ERR_RELEASE) recovering = false;

        double boost = 0.0;
        if (recovering) {
            double t = recTimer.seconds();
            if (t < REC_BOOST_TIME_S) {
                double taper = 1 - (t / REC_BOOST_TIME_S);
                double scale = Math.min(1, Math.max(0, (err - REC_ERR_RELEASE) / (REC_ERR_THRESH - REC_ERR_RELEASE)));
                boost = REC_MAX_BOOST * taper * scale;
            } else recovering = false;
        }

        double cmd = baseFF + KP * err + KI * integral + KD * deriv + boost;

        if (Math.abs(err) < 50) integral = 0;

        return Math.max(0, Math.min(1, cmd));
    }

    private void resetPidState() {
        integral = 0;
        lastErr = 0;
        lastTime = System.nanoTime();
        recovering = true;
        recTimer.reset();
    }

    // ===== Utils =====
    private double ticksPerSecToRpm(double tps) { return tps * 60.0 / SHOOTER_CPR; }

    private void setLight(boolean on) { light.setPosition(on ? 1.0 : 0.0); }

    private double getBatteryVoltage() {
        double sum = 0, count = 0;
        for (VoltageSensor s : hardwareMap.voltageSensor) {
            double v = s.getVoltage();
            if (v > 0) { sum += v; count++; }
        }
        return count > 0 ? sum / count : 12.0;
    }

    private double shapeInput(double v) {
        if (v >= 0)
            if (v < 0.05) return 0;
            else if (v < 0.6) return 0.2;
            else return Math.pow(v, 5) + 0.2;
        else if (v > -0.05) return 0;
        else if (v > -0.6) return -0.2;
        else return Math.pow(v, 5) - 0.2;
    }

    private double shapeTurn(double v) {
        if (v >= 0)
            if (v < 0.05) return 0;
            else if (v < 0.6) return 0.2;
            else if (v < 0.85) return 0.25;
            else return 1;
        else if (v > -0.1) return 0;
        else if (v > -0.6) return -0.2;
        else if (v > -0.85) return -0.25;
        else return -1;
    }
}
