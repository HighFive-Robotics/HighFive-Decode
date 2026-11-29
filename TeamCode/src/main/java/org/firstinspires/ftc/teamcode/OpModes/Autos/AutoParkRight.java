package org.firstinspires.ftc.teamcode.OpModes.Autos;

import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.Core.Robot;

@Autonomous
public class AutoParkRight extends LinearOpMode{

    ElapsedTime time = new ElapsedTime();

    public Robot robot;
    public int state = 0;

    public Pose startPose = new Pose(0, 0, Math.toRadians(0));

    public Pose parkPose = new Pose(7, 73, Math.toRadians(0));
    public Pose controlPoint = new Pose(23, 34, Math.toRadians(0));

    @Override
    public void runOpMode() throws InterruptedException {
        robot = new Robot(hardwareMap, startPose, true, Constants.Color.Red, telemetry, gamepad1);

        PathChain parkPath = robot.drive.pathBuilder()
                .addPath(new BezierCurve(startPose, controlPoint, parkPose))
                .setLinearHeadingInterpolation(startPose.getHeading(), parkPose.getHeading())
                .build();

        waitForStart();
        time.reset();

        while (opModeIsActive()){

            switch (state) {
                case 0:
                    if(time.milliseconds() >= 100){
                        robot.drive.followPath(parkPath, true);
                        robot.drive.setMaxPower(0.5);
                        state = 1;
                    }
                    break;
                case 1:

            }
            robot.update();
        }
    }
}
