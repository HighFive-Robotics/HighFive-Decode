package org.firstinspires.ftc.teamcode.Core;

import static org.firstinspires.ftc.teamcode.Constants.Color.Blue;
import static org.firstinspires.ftc.teamcode.Constants.IntakeConstants.ArmIntake.initPose;
import static org.firstinspires.ftc.teamcode.Constants.OuttakeConstants.Claw.clawOpenPose;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.Core.Hardware.HighModule;
import org.firstinspires.ftc.teamcode.Core.Module.Intake.Arm;
import org.firstinspires.ftc.teamcode.Core.Module.Intake.Intake;
import org.firstinspires.ftc.teamcode.Core.Module.Outtake.Belt;
import org.firstinspires.ftc.teamcode.Core.Module.Outtake.Claw;
import org.firstinspires.ftc.teamcode.Core.Module.Outtake.Lift;

import java.util.List;

public class Robot extends HighModule {

    protected HardwareMap hardwareMap;
    Telemetry telemetry;

    boolean collect1 = false;
    boolean wait1 = false;
    boolean down1 = false;
    boolean stem1 = false;
    boolean stem2 = false;
    boolean flower1 = false;
    boolean pollinate1 = false;
    boolean wait2 = false;
    boolean wait3 = false;

    public Actions lastAction = Actions.None;
    public Constants.Color allianceColor;

    public Follower drive;
    public Lift lift;
    public Claw claw;
    public Arm arm;
    public Intake intake;
    public Belt belt;
    public List<LynxModule> allHubs;

    boolean isAuto;

    public int cycles = 0;

    public enum Actions {
        Collect,
        Wait,
        Down,
        Flower,
        None
    }

    public Robot(HardwareMap hardwareMap, Pose startPose, boolean isAuto, Constants.Color allianceColor, Telemetry telemetry, Gamepad gamepad) {
        this.telemetry = telemetry;
        this.hardwareMap = hardwareMap;
        this.isAuto = isAuto;
        this.allianceColor = allianceColor;

        lift = new Lift(hardwareMap);
        claw = new Claw(hardwareMap, clawOpenPose,isAuto);
        arm = new Arm(hardwareMap, initPose,isAuto);
        intake = new Intake(hardwareMap);
        belt = new Belt(hardwareMap);

        drive = Constants.createFollower(hardwareMap);
        drive.setStartingPose(startPose);
        drive.setPose(startPose);
        if (!isAuto) {
            if (allianceColor == Blue) {
                drive.startFieldCentricDrive(gamepad, true, Math.PI);
            } else {
                drive.startFieldCentricDrive(gamepad, true, 0);
            }
        }
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
    }

    public Robot(HardwareMap hardwareMap, Pose startPose, boolean isAuto, Constants.Color allianceColor, Telemetry telemetry) {
        this.telemetry = telemetry;
        this.hardwareMap = hardwareMap;
        this.isAuto = isAuto;
        this.allianceColor = allianceColor;

        lift = new Lift(hardwareMap);
        claw = new Claw(hardwareMap, clawOpenPose,isAuto);
        arm = new Arm(hardwareMap, initPose,isAuto);
        intake = new Intake(hardwareMap);

        drive = Constants.createFollower(hardwareMap);
        drive.setStartingPose(startPose);
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
    }

    public void setAction(Actions action) {
        lastAction = action;
        switch(action){
            case Collect:
                arm.setState(Arm.States.Collect,400);
                collect1=true;
                break;
            case Wait:
                arm.setState(Arm.States.Wait,400);
                wait1=true;
                break;
            case Down:
                arm.setState(Arm.States.Wait,400);
                down1=true;
                break;
            case Flower:
                arm.setState(Arm.States.Flower,400);
                flower1=true;
                break;
        }
    }

    @Override
    public void update() {
        if(collect1 && arm.atTarget()){
            intake.setState(Intake.States.Collect);
            collect1=false;
        }
        if(wait1 && arm.atTarget()){
            intake.setState(Intake.States.Wait);
            wait1=false;
        }
        if(down1 && arm.atTarget()){
            lift.setState(Lift.States.Collect);
            down1=false;
            stem2=false;
        }
        if(flower1 && arm.atTarget()){
            lift.setState(Lift.States.Flower);
            flower1=false;
        }

        lift.update();
        drive.update();
        claw.update();
        arm.update();
        intake.update();
        belt.update();

        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
    }
}
