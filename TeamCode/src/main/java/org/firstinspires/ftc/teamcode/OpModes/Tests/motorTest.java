package org.firstinspires.ftc.teamcode.OpModes.Tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.List;

//5213 5245   5299 5236  5269 5419

@Config
@TeleOp(name = "Flywheel")
public class motorTest  extends LinearOpMode {
    ElapsedTime timer = new ElapsedTime();
    ElapsedTime timer2 = new ElapsedTime();
    DcMotorEx motor;

    boolean yes = false, reset = true;

    public static double target1 = 0, target2 = 2500, target = 0, prevTarget = 0;
    public static double kP = 0.002, kD = 0, kI = 0;
    public static double kS = 0.11, kV = 0.00016, kA = 0.00016;
    public static double maxAcceleration = 5250;//RPM/s

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        motor = hardwareMap.get(DcMotorEx.class, "M");
        motor.setDirection(DcMotorSimple.Direction.REVERSE);

        double error, prevError = 0, acceleration, remainingRpmChange = 0, step;
        double power, feedforward, rampedTargetRpm, totalError = 0, velocity = 0;
        double deltaTime;
        double time = -1;

        waitForStart();
        rampedTargetRpm = motor.getVelocity() / 28 * 60;
        timer.reset();
        while (opModeIsActive()){

            for (LynxModule hub : hubs) hub.clearBulkCache();

            if(gamepad1.crossWasPressed()){
                target = target2;
                totalError = 0;
                time = -1;
            }
            if(gamepad1.bWasPressed()){
                target = target1;
                totalError = 0;
                time = -1;
            }

            double voltage = hardwareMap.voltageSensor.iterator().next().getVoltage();
            deltaTime = timer.seconds();
            timer.reset();
            velocity = motor.getVelocity() / 28 * 60;
            error = rampedTargetRpm - velocity;

            step = Range.clip(remainingRpmChange, -maxAcceleration * deltaTime, maxAcceleration * deltaTime);
            rampedTargetRpm += step;
            remainingRpmChange = target - rampedTargetRpm;
            acceleration = step / deltaTime;

            // feedforward = Math.signum(target) * kS + kV * target + kA * acceleration;
            feedforward = Math.signum(rampedTargetRpm) * kS + kV * rampedTargetRpm + kA * acceleration;

            totalError += deltaTime * error;
            totalError = totalError < -1 ? -1 : Math.min(1, totalError);

            power = Range.clip((kP * error + kD * (error - prevError) / deltaTime + kI * totalError + feedforward) * 13 / voltage, -1, 1);

            motor.setPower(power);
            telemetry.addData("Target: ", target);
            telemetry.addData("Ramped Target: ", rampedTargetRpm);
            telemetry.addData("Final RPM:", velocity);
            telemetry.addData("Power:", power);
            telemetry.addData("Time after reaching real target: ", time);
            if(Math.abs(target-velocity) <= 45 && yes){
                time = timer2.seconds();
                yes = false;
                reset = true;
            }
            if(target-velocity >= 100){
                if(reset){
                    timer2.reset();
                }
                reset = false;
                yes = true;
            }
            telemetry.update();
            prevError = error;
            prevTarget = target;
        }
    }
}
