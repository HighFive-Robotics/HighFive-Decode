package org.firstinspires.ftc.teamcode.OpModes.TeleOps;

import static org.firstinspires.ftc.teamcode.Constants.Globals.autoColor;
import static org.firstinspires.ftc.teamcode.Constants.Globals.finalAutoPose;


import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Core.Hardware.HighMotor;
import org.firstinspires.ftc.teamcode.Core.Module.Intake.Arm;
import org.firstinspires.ftc.teamcode.Core.Module.Intake.Intake;
import org.firstinspires.ftc.teamcode.Core.Module.Outtake.Claw;
import org.firstinspires.ftc.teamcode.Core.Robot;

@Config
@TeleOp(name = "🐝TeleOp🐝")
public class TeleOpMaxVerstapen extends LinearOpMode {

    boolean down = true;
    Robot robot;

    @Override
    public void runOpMode() throws InterruptedException
    {
        robot = new Robot(hardwareMap ,finalAutoPose, false , autoColor, telemetry, gamepad1);
        robot.belt.beltMotor.setRunMode(HighMotor.RunMode.Standard);
        waitForStart();
        while(opModeIsActive()){
            if(gamepad2.aWasPressed()){
                robot.setAction(Robot.Actions.Flower);
            }
            if(gamepad2.bWasPressed()){
                robot.setAction(Robot.Actions.Down);
            }
            robot.belt.beltMotor.setPower(0);
            if(gamepad2.x){
                robot.belt.beltMotor.setPower(0.5);
            }
            if(gamepad2.y){
                robot.belt.beltMotor.setPower(-0.5);
            }
            if(gamepad2.rightBumperWasPressed()){
                robot.claw.setState(Claw.States.Closed);
            }
            if(gamepad2.leftBumperWasPressed()){
                robot.claw.setState(Claw.States.Open);
            }
            if(gamepad2.dpadUpWasPressed()){
                robot.lift.setTarget(robot.lift.getTarget()+100);
            }
            if(gamepad2.dpadDownWasPressed()){
                robot.lift.setTarget(robot.lift.getTarget()-50);
            }
            if(Math.abs(gamepad2.right_stick_y) >= 0.5){
                robot.lift.setTarget(robot.lift.getTarget()-10*gamepad2.right_stick_y);
            }
            if(gamepad1.rightTriggerWasPressed()){
                robot.setAction(Robot.Actions.Collect);
            }
            else if(gamepad1.left_trigger >= 0.5){
                robot.intake.setState(Intake.States.Spit);
            } else if(gamepad1.right_bumper){
                robot.intake.setState(Intake.States.Push);
            } else if(gamepad1.left_bumper){
                robot.intake.setState(Intake.States.PushOne);
            } else if(gamepad1.right_trigger <= 0.5){
                if(robot.arm.getState() == Arm.States.Collect && down){
                    robot.setAction(Robot.Actions.Wait);
                } else {
                    robot.intake.setState(Intake.States.Wait);
                }
            }
            if(gamepad1.rightStickButtonWasPressed()){
                down = false;
            }
            if(gamepad1.leftStickButtonWasPressed()){
                down = true;
            }

            if(gamepad1.psWasPressed()){
                robot.drive.resetTeleOpHeading();
            }

            telemetry.addData("Lift At Target:", robot.lift.atTarget());
            telemetry.addData("Lift Target:", robot.lift.getTarget());
            telemetry.addData("Lift Ticks:", robot.lift.getCurrentPosition());
            telemetry.addData("Belt At Target:", robot.belt.atTarget());
            telemetry.addData("Belt Target:", robot.belt.getTarget());
            telemetry.addData("Belt Ticks:", robot.belt.getCurrentPosition());
            telemetry.addData("Pose:", robot.drive.getPose());
            telemetry.update();
            robot.update();
        }
        requestOpModeStop();
    }
}
