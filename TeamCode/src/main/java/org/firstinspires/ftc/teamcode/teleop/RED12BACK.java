package org.firstinspires.ftc.teamcode.teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.SparkFunOTOSDrive;

@Autonomous(name = "Red12back_ALL_FRONT", group = "Auton")
public final class RED12BACK extends LinearOpMode {

    // ===== Hardware =====
    private Servo hood, light, Flap, turret;
    private CRServo intake;
    private DcMotor midtake;
    private DcMotorEx shooter;

    // ===== Shooter PID constants =====
    private static final double SHOOTER_CPR = 28.0;
    private static final double kS = 0.12;
    private static final double kV = 1.24;
    private static final double KP_NEAR = 0.0012;
    private static final double KD_NEAR = 0.0019;
    private static final double KP_FAR  = 0.0025;
    private static final double KD_FAR  = 0.0026;
    private static final double KI      = 0.00008;

    private static final double NEAR_BAND_RPM = 120.0;
    private static final double I_ZONE_RPM = 500.0;
    private static final double I_MAX = 0.25 / KI;

    private static final double REC_ERR_THRESH   = 360.0;
    private static final double REC_ERR_RELEASE  = 160.0;
    private static final double REC_MAX_BOOST    = 0.36;
    private static final double REC_BOOST_TIME_S = 0.45;

    private static final double DECEL_PULSE_POWER  = -0.30;
    private static final double DECEL_PULSE_TIME_S = 0.12;

    private static final double OVERSHOOT_START = 150.0;
    private static final double OVERSHOOT_MAX_BRAKE = -0.35;

    // faster response filter for auto
    private static final double RPM_ALPHA = 0.55;

    // PID state
    private double integral = 0, lastErr = 0, smoothedRPM = 0;
    private long lastTime = 0;

    private long xoffset = 92; // -34
    private long yoffset = 0;  // -34

    private long hoffset = -0; // -34
    private boolean recovering = false, decelPulsing = false;
    private final ElapsedTime recTimer = new ElapsedTime();
    private final ElapsedTime decelTimer = new ElapsedTime();

    private double shooterTargetRPM = 2200;
    private volatile boolean pathDone = false;

    @Override
    public void runOpMode() throws InterruptedException {
        // ===== Hardware Map =====
        midtake = hardwareMap.get(DcMotor.class, "Sh2");
        shooter = hardwareMap.get(DcMotorEx.class, "Sh1");
        intake = hardwareMap.get(CRServo.class, "intake");
        hood = hardwareMap.get(Servo.class, "hood");
        light = hardwareMap.get(Servo.class, "light");
        Flap = hardwareMap.get(Servo.class, "Flap");
        turret = hardwareMap.get(Servo.class, "turret");

        SparkFunOTOSDrive drive = new SparkFunOTOSDrive(hardwareMap, new Pose2d(0, 0, 0));
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        setLight(false);

        telemetry.addLine("Ready - Press Start");
        telemetry.update();
        Flap.setPosition(0);
        hood.setPosition(0);
        waitForStart();
        turret.setPosition(0.745);
        if (isStopRequested()) return;

        Pose2d beginPose = new Pose2d(0, 0, 0);

        // ===== PATH BUILD (RED MIRROR) =====
        Action drivePath = new SequentialAction(
                drive.actionBuilder(beginPose)
                        // 1st shooting pos (mirrored)
                        .strafeToLinearHeading(
                                new Vector2d(2 + xoffset, -7 + yoffset),
                                Math.toRadians(-90),
                                new TranslationalVelConstraint(80)
                        )
                        .afterDisp(0, new InstantAction(() -> {
                            shooterTargetRPM = 2150;
                            resetPidState();
                            startIntakeAction();
                            shoot3();
                        }))
                        .waitSeconds(1.1)

                        // 2nd: move to pick up (mirrored)
                        .strafeToLinearHeading(
                                new Vector2d(-17 + xoffset, -9 + yoffset),
                                Math.toRadians(-90),
                                new TranslationalVelConstraint(60)
                        )
                        .waitSeconds(0.05)
                        .strafeToLinearHeading(
                                new Vector2d(-17 + xoffset, -36 + yoffset),
                                Math.toRadians(-90),
                                new TranslationalVelConstraint(25)
                        )
                        .afterDisp(0, new InstantAction(this::stopIntakeAction))

                        // move to small turn (mirrored)
                        .strafeToLinearHeading(
                                new Vector2d(-26 + xoffset, -38 + yoffset),
                                Math.toRadians(-13),
                                new TranslationalVelConstraint(18)
                        )
                        .waitSeconds(0.15)

                        // back to shooting (mirrored)
                        .strafeToLinearHeading(
                                new Vector2d(2 + xoffset, -7 + yoffset),
                                Math.toRadians(-90)
                        )
                        .afterDisp(0, new InstantAction(() -> {
                            shooterTargetRPM = 2150;
                            resetPidState();
                            startIntakeAction();
                            shoot3();
                        }))
                        .waitSeconds(1.1)

                        // 3rd cycle (mirrored)
                        .strafeToLinearHeading(
                                new Vector2d(-42.965 + xoffset, -8 + yoffset),
                                Math.toRadians(-90)
                        )
                        .strafeToConstantHeading(
                                new Vector2d(-42.5 + xoffset, -40 + yoffset),
                                new TranslationalVelConstraint(35)
                        )
                        .afterDisp(0, new InstantAction(this::stopIntakeAction))
                        .strafeToConstantHeading(
                                new Vector2d(-42.5 + xoffset, -25 + yoffset)
                        )

                        // back to shoot (mirrored)
                        .strafeToLinearHeading(
                                new Vector2d(2 + xoffset, -7 + yoffset),
                                Math.toRadians(-90)
                        )
                        .afterDisp(0, new InstantAction(() -> {
                            shooterTargetRPM = 2150;
                            resetPidState();
                            startIntakeAction();
                            shoot3();
                        }))
                        .waitSeconds(1.1)

                        // 4th cycle (mirrored)
                        .strafeToLinearHeading(
                                new Vector2d(-66 + xoffset, -8 + yoffset),
                                Math.toRadians(-90)
                        )
                        .strafeToConstantHeading(
                                new Vector2d(-66 + xoffset, -40 + yoffset),
                                new TranslationalVelConstraint(35)
                        )
                        .afterDisp(0, new InstantAction(this::stopIntakeAction))
                        .strafeToConstantHeading(
                                new Vector2d(-66 + xoffset, -35 + yoffset)
                        )

                        // final shoot (mirrored)
                        .strafeToLinearHeading(
                                new Vector2d(2 + xoffset, -7 + yoffset),
                                Math.toRadians(-90),
                                new TranslationalVelConstraint(72.5)
                        )
                        .afterDisp(0, new InstantAction(() -> {
                            shooterTargetRPM = 2150;
                            resetPidState();
                            startIntakeAction();
                            shoot3();
                        }))
                        .waitSeconds(1.1)

                        // final park (mirrored)
                        .strafeToLinearHeading(
                                new Vector2d(-30 + xoffset, -7 + yoffset),
                                Math.toRadians(-45),
                                new TranslationalVelConstraint(100)
                        )

                        .build(),
                new InstantAction(() -> pathDone = true)
        );

        // ===== PID + Path Execution =====
        try {
            Thread shooterThread = new Thread(() -> {
                lastTime = System.nanoTime();
                while (opModeIsActive() && !pathDone) {
                    runShooterPID();
                    telemetry.addData("Target RPM", shooterTargetRPM);
                    telemetry.addData("RPM", smoothedRPM);
                    telemetry.addData("Err", shooterTargetRPM - smoothedRPM);
                    telemetry.addData("Power", shooter.getPower());
                    telemetry.addData("Recovering", recovering);
                    telemetry.addData("RecTimer", recTimer.seconds());
                    telemetry.update();
                    sleep(10);
                }
            });
            shooterThread.start();
            Actions.runBlocking(drivePath);
        } catch (Exception e) {
            telemetry.addLine("Error: " + e.getMessage());
        } finally {
            stopIntakeAction();
            shooter.setPower(0);
            telemetry.addLine("Auton finished safely");
            telemetry.update();
        }
    }

    // =========================================================
    // =============== SUPPORT FUNCTIONS =======================
    // =========================================================

    private void runShooterPID() {
        double rpmRaw = Math.abs(ticksPerSecToRpm(shooter.getVelocity()));
        smoothedRPM = (0.55 * rpmRaw) + (0.45 * smoothedRPM);

        double err = shooterTargetRPM - smoothedRPM;
        double powerCmd;

        double percent = (shooterTargetRPM <= 0) ? 0 : shooterTargetRPM / 6000.0;
        double baseFF = kS + kV * percent;
        double vBatt = getBatteryVoltage();
        if (vBatt > 6 && vBatt < 15) baseFF *= (12.0 / vBatt);

        if (!recovering && err > REC_ERR_THRESH) {
            recovering = true;
            recTimer.reset();
        }

        if (decelPulsing && decelTimer.seconds() < DECEL_PULSE_TIME_S) {
            shooter.setPower(DECEL_PULSE_POWER);
            return;
        }

        powerCmd = pidfCommand(err, shooterTargetRPM);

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
        shooter.setPower(Math.max(-1, Math.min(1, powerCmd)));
    }

    private double pidfCommand(double err, double targetRPM) {
        long now = System.nanoTime();
        double dt = (now - lastTime) / 1e9;
        lastTime = now;
        if (dt <= 0) dt = 1e-3;

        double KP = (Math.abs(err) > NEAR_BAND_RPM) ? KP_FAR : KP_NEAR;
        double KD = (Math.abs(err) > NEAR_BAND_RPM) ? KD_FAR : KD_NEAR;

        if (Math.abs(err) < I_ZONE_RPM) {
            integral += err * dt;
            if (integral > I_MAX) integral = I_MAX;
            if (integral < -I_MAX) integral = -I_MAX;
        } else integral = 0;

        double deriv = (err - lastErr) / dt;
        lastErr = err;

        double percent = (targetRPM <= 0) ? 0 : targetRPM / 6000.0;
        double baseFF = kS + kV * percent;
        double vBatt = getBatteryVoltage();
        if (vBatt > 6 && vBatt < 15) baseFF *= (12.0 / vBatt);

        if (!recovering && err > REC_ERR_THRESH) { recovering = true; recTimer.reset(); }
        if (recovering && err < REC_ERR_RELEASE)  { recovering = false; }

        double boost = 0.0;
        if (recovering) {
            double t = recTimer.seconds();
            if (t < REC_BOOST_TIME_S) {
                double taper = 1 - (t / REC_BOOST_TIME_S);
                double errScale = Math.min(1.0, Math.max(0.0,
                        (err - REC_ERR_RELEASE) / (REC_ERR_THRESH - REC_ERR_RELEASE)));
                boost = REC_MAX_BOOST * taper * errScale;
            } else recovering = false;
        }

        double cmd = baseFF + (KP * err) + (KI * integral) + (KD * deriv) + boost;
        if (Math.abs(err) < 50) integral = 0;
        return Math.max(0, Math.min(1, cmd));
    }

    private double ticksPerSecToRpm(double tps) { return tps * 60.0 / SHOOTER_CPR; }

    private double getBatteryVoltage() {
        double v = 0, n = 0;
        for (VoltageSensor s : hardwareMap.voltageSensor) {
            double r = s.getVoltage();
            if (r > 0) { v += r; n++; }
        }
        return (n > 0) ? (v / n) : 12.0;
    }

    private void resetPidState() {
        integral = 0;
        lastErr = 0;
        recovering = true;
        recTimer.reset();
        lastTime = System.nanoTime();
    }

    public void setLight(boolean on) { light.setPosition(on ? 1.0 : 0.0); }
    public void startIntakeAction() { intake.setPower(1.0); midtake.setPower(1.0); }
    public void startMIDIntakeAction() { intake.setPower(0.0); midtake.setPower(1.0); }
    public void stopIntakeAction() { intake.setPower(1); midtake.setPower(0.0); }
    public void flapset() { Flap.setPosition(0); }

    public void shoot3() {
        new Thread(() -> {
            try {
                Flap.setPosition(0.32);
                Thread.sleep(1500);
                Flap.setPosition(0.8);
            } catch (InterruptedException e) {
                e.printStackTrace();
            }
        }).start();
    }
}
