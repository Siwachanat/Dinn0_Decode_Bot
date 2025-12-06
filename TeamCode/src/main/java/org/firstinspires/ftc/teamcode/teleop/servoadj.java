package org.firstinspires.ftc.teamcode.teleop;


import static java.lang.Math.abs;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import com.acmerobotics.roadrunner.Pose2d;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.Drawing;
import org.firstinspires.ftc.teamcode.TankDrive;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.List;

@TeleOp(name = "servoadj", group = "TeleOp")

public class servoadj extends LinearOpMode {

    public Limelight3A limelight;
    private Servo turret;

    private void turn(double power) {
//        drive.rightFront.setPower(-power);
//        drive.leftFront.setPower(power);
//        drive.rightBack.setPower(-power);
//        drive.leftBack.setPower(power);
    }



    private void stopp() {
//        drive.leftFront.setPower(0);
//        drive.leftBack.setPower(0);
//        drive.rightFront.setPower(0);
//        drive.rightBack.setPower(0);
    }

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        turret = hardwareMap.get(Servo.class,"turret");

        double spy = 0;
        double spx = 0;
        double spr = 0;
        double tx = 0;
        double lasterror;
        boolean align = true;
        double xx=0,yy=0;
        double lastposition = 0.5;
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(50);
        limelight.pipelineSwitch(1);
        limelight.start();
        limelight.pipelineSwitch(0);
        int id =0;
        LLResult result = limelight.getLatestResult();
        //List<LLResultTypes.FiducialResult> fiducialresults = result.getFiducialResults();
        waitForStart();
        double lastAngle = 0.5;

        //control loop

        while (opModeIsActive()) {

            result = limelight.getLatestResult();
            tx = result.getTx();
            if(gamepad1.a) align = false;
            if(!align){
                if(abs(tx)>2){
                    lastposition = lastposition + (tx/6750);
                    turret.setPosition(lastposition);
                }else align = true;

            }

            if(gamepad1.b){
                turret.setPosition(0.5);
                lastposition = 0.5;
            }if(gamepad1.y){
                turret.setPosition(0);
                lastposition = 0;
            }
            if(gamepad1.x){
                turret.setPosition(1);
                lastposition = 1;
            }

            telemetry.addData("tx",tx);
            telemetry.addData("last pose",lastposition);
            telemetry.update();

        }
    }
}