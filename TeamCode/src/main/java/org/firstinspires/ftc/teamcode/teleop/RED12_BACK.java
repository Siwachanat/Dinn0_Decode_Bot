package org.firstinspires.ftc.teamcode.teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.SparkFunOTOSDrive;

@Autonomous(name = "RED12BACKtoFRONT", group = "Auton")
public final class RED12_BACK extends LinearOpMode {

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
    private static final double REC_BOOST_TIME_S = 0.45; // extended for better recovery

    private static final double DECEL_PULSE_POWER  = -0.30;
    private static final double DECEL_PULSE_TIME_S = 0.12;

    private static final double OVERSHOOT_START = 150.0;
    private static final double OVERSHOOT_MAX_BRAKE = -0.35;

    // faster response filter for auto
    private static final double RPM_ALPHA = 0.55;

    // PID state
    private double integral = 0, lastErr = 0, smoothedRPM = 0;
    private long lastTime = 0;

    private long xoffset = 0;//-34
    private long yoffset = 0;//-34

    private long hoffset = -0;//-34
    private boolean recovering = false, decelPulsing = false;
    private final ElapsedTime recTimer = new ElapsedTime();
    private final ElapsedTime decelTimer = new ElapsedTime();

    private double shooterTargetRPM = 3200; // changed to 3000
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
        Flap.setPosition(0.8);
        hood.setPosition(0.9);
        waitForStart();
        turret.setPosition(0.7);
        if (isStopRequested()) return;

        Pose2d beginPose = new Pose2d(0, 0, 0);

        // ===== PATH BUILD =====3
        Action drivePath = new SequentialAction(
                drive.actionBuilder(beginPose)
                        .waitSeconds(0.8)
                        .strafeToConstantHeading(new Vector2d(10,5),new TranslationalVelConstraint(35),new ProfileAccelConstraint(-25,35))
                        .afterDisp(0, new InstantAction(() -> {
                            shooterTargetRPM = 3200;
                            resetPidState();
                            startIntakeAction();
                            shoot3();
                        }))
                        .waitSeconds(1)////
                        .afterDisp(0, new InstantAction(() -> {
                            shooterTargetRPM = 2400;
                            turret.setPosition(0.08);
                            resetPidState();
                            startIntakeAction();
                            hood.setPosition(0.425);
                        }))
                        .strafeToLinearHeading(new Vector2d(77,-7),Math.toRadians(-90),new TranslationalVelConstraint(60),new ProfileAccelConstraint(-50,45))
                        .strafeToConstantHeading(new Vector2d(77,-38),new TranslationalVelConstraint(35),new ProfileAccelConstraint(-25,35))
                        .strafeToLinearHeading(new Vector2d(68.5,-39),Math.toRadians(9),new TranslationalVelConstraint(20),new ProfileAccelConstraint(-20,20))
                        .strafeToLinearHeading(new Vector2d(77,2),Math.toRadians(-90),new TranslationalVelConstraint(60),new ProfileAccelConstraint(-50,45))
                        .afterDisp(0, new InstantAction(() -> {
                            shooterTargetRPM = 2400;
                            resetPidState();
                            startIntakeAction();
                            shoot3();
                        }))
                        .waitSeconds(1)////
                        .strafeToLinearHeading(new Vector2d(52,-7),Math.toRadians(-90),new TranslationalVelConstraint(60),new ProfileAccelConstraint(-50,45))
                        .strafeToConstantHeading(new Vector2d(52,-38),new TranslationalVelConstraint(35),new ProfileAccelConstraint(-25,35))
                        .strafeToLinearHeading(new Vector2d(77,2),Math.toRadians(-90),new TranslationalVelConstraint(60),new ProfileAccelConstraint(-50,45))
                        .afterDisp(0, new InstantAction(() -> {
                            shooterTargetRPM = 2400;
                            resetPidState();
                            startIntakeAction();
                            shoot3();
                        }))
                        .waitSeconds(1)////
                        .afterDisp(0, new InstantAction(() -> {
                            shooterTargetRPM = 3200;
                            turret.setPosition(0.7);
                            resetPidState();
                            startIntakeAction();
                            hood.setPosition(0.9);
                        }))
                        .strafeToLinearHeading(new Vector2d(27,-7),Math.toRadians(-90),new TranslationalVelConstraint(60),new ProfileAccelConstraint(-50,45))
                        .strafeToConstantHeading(new Vector2d(27,-42),new TranslationalVelConstraint(35),new ProfileAccelConstraint(-25,35))
                        .strafeToLinearHeading(new Vector2d(10,5),Math.toRadians(0),new TranslationalVelConstraint(60),new ProfileAccelConstraint(-50,45))
                        .afterDisp(0, new InstantAction(() -> {
                            shooterTargetRPM = 3200;
                            resetPidState();
                            startIntakeAction();
                            shoot3();
                        }))
                        .waitSeconds(1)////
                        .strafeToLinearHeading(new Vector2d(5,-47),Math.toRadians(-90),new TranslationalVelConstraint(60),new ProfileAccelConstraint(-50,45))
                        .strafeToConstantHeading(new Vector2d(5,-30),new TranslationalVelConstraint(45),new ProfileAccelConstraint(-30,35))
                        .strafeToConstantHeading(new Vector2d(0,-47),new TranslationalVelConstraint(45),new ProfileAccelConstraint(-30,35))
                        .strafeToLinearHeading(new Vector2d(10,5),Math.toRadians(0),new TranslationalVelConstraint(60),new ProfileAccelConstraint(-50,45))
                        .afterDisp(0, new InstantAction(() -> {
                            shooterTargetRPM = 3200;
                            resetPidState();
                            startIntakeAction();
                            shoot3();
                        }))
                        .waitSeconds(1)////
                        .strafeToLinearHeading(new Vector2d(5,-47),Math.toRadians(-90),new TranslationalVelConstraint(60),new ProfileAccelConstraint(-50,45))
                        .strafeToConstantHeading(new Vector2d(5,-30),new TranslationalVelConstraint(45),new ProfileAccelConstraint(-30,35))
                        .strafeToConstantHeading(new Vector2d(8,-48),new TranslationalVelConstraint(45),new ProfileAccelConstraint(-30,35))
                        .strafeToLinearHeading(new Vector2d(10,5),Math.toRadians(0),new TranslationalVelConstraint(60),new ProfileAccelConstraint(-50,45))
                        .afterDisp(0, new InstantAction(() -> {
                            shooterTargetRPM = 3200;
                            resetPidState();
                            startIntakeAction();
                            shoot3();
                        }))
                        .waitSeconds(1)////
                        .build(),
                new InstantAction(() -> pathDone = true)
        );

        // ===== PID + Path Execution =====
        try {
            Thread shooterThread = new Thread(() -> {
                lastTime = System.nanoTime();
                while (opModeIsActive() && !pathDone) {
                    runShooterPID();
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
        smoothedRPM = (0.55 * rpmRaw) + (0.45 * smoothedRPM); // faster filter

        double err = shooterTargetRPM - smoothedRPM;
        double powerCmd;

        double percent = (shooterTargetRPM <= 0) ? 0 : shooterTargetRPM / 6000.0;
        double baseFF = kS + kV * percent;
        double vBatt = getBatteryVoltage();
        if (vBatt > 6 && vBatt < 15) baseFF *= (12.0 / vBatt);

        // Fast recovery trigger for shot RPM drop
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
        integral = 0; lastErr = 0; recovering = true; recTimer.reset(); lastTime = System.nanoTime();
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
