package org.firstinspires.ftc.teamcode.Core.Module.Outtake;

import static org.firstinspires.ftc.teamcode.Constants.DeviceNames.clawLeftServoName;
import static org.firstinspires.ftc.teamcode.Constants.DeviceNames.clawRightServoName;
import static org.firstinspires.ftc.teamcode.Constants.OuttakeConstants.Claw.clawClosePose;
import static org.firstinspires.ftc.teamcode.Constants.OuttakeConstants.Claw.clawOpenPose;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Core.Hardware.HighModule;
import org.firstinspires.ftc.teamcode.Core.Hardware.HighServo;


public class Claw extends HighModule {

    public HighServo clawLeft, clawRight;
    public States state = States.None;
    private double target;

    public enum States{
        Closed,
        ClosedTransfer,
        Open,
        None
    }


    public Claw(HardwareMap hardwareMap, double initPosition, boolean isAuto) {
        clawLeft = new HighServo(hardwareMap.get(Servo.class, clawLeftServoName), HighServo.RunMode.Standard, initPosition, isAuto);
        clawRight = new HighServo(hardwareMap.get(Servo.class, clawRightServoName), HighServo.RunMode.Standard, initPosition, isAuto);
        target = clawClosePose;
    }

    public void setState(States state){
        this.state = state;
        switch(state){
            case Closed:
                setTarget(clawClosePose);
                break;
            case Open:
                setTarget(clawOpenPose);
                break;
        }
    }

    public void setState(States state, double time){
        this.state = state;
        switch(state){
            case Closed:
                setTarget(clawClosePose, time);
                break;
            case Open:
                setTarget(clawOpenPose, time);
                break;
        }
    }

    @Override
    public void setTarget(double target) {
        this.target = target;
        clawLeft.setPosition(target);
        clawRight.setPosition(target);
    }

    @Override
    public void setTarget(double target, double time) {
        this.target = target;
        clawLeft.setPosition(target, time);
        clawRight.setPosition(target);
    }

    @Override
    public boolean atTarget() {
        return clawLeft.atTarget();
    }

    @Override
    public double getTarget() {
        return target;
    }


    public States getState() {
        return state;
    }

    @Override
    public void update() {
        clawLeft.update();
        clawRight.update();
    }
}