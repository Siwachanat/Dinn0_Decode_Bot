package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "lift_test", group = "Lift")
public class lift_test extends LinearOpMode {

    private static final double kP_SPEED_SYNC = 0.0006;

    // goBILDA 1620 RPM → encoder 28 ticks per rev
    private static final double TICKS_PER_REV = 28.0;
    private static final double MAX_RPM = 1620.0;

    // Drum diameter (mm)
    private static final double DRUM_DIAMETER_MM = 45.0;

    private static final int FIRST_POSITION = 0;

    @Override
    public void runOpMode() throws InterruptedException {

        DcMotorEx tsubaki1 = hardwareMap.get(DcMotorEx.class, "tsubaki1");
        DcMotorEx tsubaki2 = hardwareMap.get(DcMotorEx.class, "tsubaki2");

        tsubaki1.setDirection(DcMotor.Direction.FORWARD);
        tsubaki2.setDirection(DcMotor.Direction.REVERSE);

        tsubaki1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        tsubaki2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        tsubaki1.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        tsubaki2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        tsubaki1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        tsubaki2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        telemetry.addLine("lift_test Ready");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            double basePower = 0;
            double targetRPM = 0;

            // STOP (bumper)
            if (gamepad1.right_bumper || gamepad1.left_bumper) {
                basePower = 0;
                targetRPM = 0;
            }

            // UP
            else if (gamepad1.dpad_up) {
                basePower = 0.7;
                targetRPM = MAX_RPM * 0.7;
            }

            // DOWN
            else if (gamepad1.dpad_down) {
                if (tsubaki1.getCurrentPosition() > FIRST_POSITION) {
                    basePower = -0.5;
                    targetRPM = MAX_RPM * 0.5;
                } else {
                    basePower = 0;
                    targetRPM = 0;
                }
            }

            // None
            else {
                basePower = 0;
                targetRPM = 0;
            }

            // Read velocities
            double vel1 = tsubaki1.getVelocity();
            double vel2 = tsubaki2.getVelocity();

            double rpm1 = (vel1 / TICKS_PER_REV) * 60.0;
            double rpm2 = (vel2 / TICKS_PER_REV) * 60.0;

            // Speed calc (m/s)
            double drumRadiusM = (DRUM_DIAMETER_MM / 2.0) / 1000.0;
            double angularV1 = vel1 * (2 * Math.PI / TICKS_PER_REV);
            double linearSpeed1 = angularV1 * drumRadiusM;

            // PID sync
            double error = vel1 - vel2;
            double correction = kP_SPEED_SYNC * error;

            double power1 = basePower;
            double power2 = basePower + correction;

            power1 = Range.clip(power1, -1.0, 1.0);
            power2 = Range.clip(power2, -1.0, 1.0);

            tsubaki1.setPower(power1);
            tsubaki2.setPower(power2);

            telemetry.addLine("=== LIFT TELEMETRY ===");
            telemetry.addData("Target RPM", "%.1f", targetRPM);

            telemetry.addData("RPM1", "%.1f", rpm1);
            telemetry.addData("RPM2", "%.1f", rpm2);

            telemetry.addData("Speed1 (m/s)", "%.3f", linearSpeed1);

            telemetry.addData("Error (ticks/s)", "%.1f", error);
            telemetry.addData("Correction", "%.5f", correction);

            telemetry.addData("Power1", "%.2f", power1);
            telemetry.addData("Power2", "%.2f", power2);

            telemetry.addData("Pos1", tsubaki1.getCurrentPosition());
            telemetry.update();
        }
    }
}
