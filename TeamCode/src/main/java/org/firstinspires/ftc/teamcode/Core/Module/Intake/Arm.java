package org.firstinspires.ftc.teamcode.Core.Module.Intake;

import static org.firstinspires.ftc.teamcode.Constants.DeviceNames.armLeftIntakeServoName;
import static org.firstinspires.ftc.teamcode.Constants.DeviceNames.armRightIntakeServoName;
import static org.firstinspires.ftc.teamcode.Constants.IntakeConstants.ArmIntake.collectPose;
import static org.firstinspires.ftc.teamcode.Constants.IntakeConstants.ArmIntake.flowerPose;
import static org.firstinspires.ftc.teamcode.Constants.IntakeConstants.ArmIntake.stemPose;
import static org.firstinspires.ftc.teamcode.Constants.IntakeConstants.ArmIntake.waitPose;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Core.Hardware.HighModule;
import org.firstinspires.ftc.teamcode.Core.Hardware.HighServo;

public class Arm extends HighModule {

    public HighServo armServoLeft, armServoRight;
    public States state = States.None;
    private double target;
    private final double [] motionProfileCoefficientsGoingDown = {6, 6, 2};
    private final double [] motionProfileCoefficientsGoingUp = {5, 5, 3};

    public enum States {
        Collect,
        Wait,
        Stem,
        Flower,
        None
    }

    public Arm(HardwareMap hardwareMap, double initPosition , boolean isAuto) {
        armServoLeft = new HighServo(hardwareMap.get(Servo.class , armLeftIntakeServoName),HighServo.RunMode.MotionProfiler , initPosition , isAuto);
        armServoRight = new HighServo(hardwareMap.get(Servo.class , armRightIntakeServoName),HighServo.RunMode.MotionProfiler , initPosition , isAuto);
        target = initPosition;
    }

    public void setState(States state) {
        this.state=state;
        switch (state){
            case Collect:
                setMotionCoefficients(motionProfileCoefficientsGoingDown);
                setTarget(collectPose);
                break;
            case Stem:
                setMotionCoefficients(motionProfileCoefficientsGoingUp);
                setTarget(stemPose);
                break;
            case Flower:
                setMotionCoefficients(motionProfileCoefficientsGoingUp);
                setTarget(flowerPose);
                break;
            case Wait:
                setMotionCoefficients(motionProfileCoefficientsGoingUp);
                setTarget(waitPose);
                break;
        }
    }

    public void setState(States state, double time) {
        this.state=state;
        switch (state){
            case Collect:
                setTarget(collectPose, time);
                break;
            case Stem:
                setTarget(stemPose, time);
                break;
            case Flower:
                setTarget(flowerPose, time);
                break;
            case Wait:
                setTarget(waitPose, time);
                break;

        }
    }

    @Override
    public void setTarget(double target) {
        this.target = target;
        armServoLeft.setPosition(target);
        armServoRight.setPosition(target);
    }

    @Override
    public void setTarget(double target, double time) {
        this.target = target;
        armServoLeft.setPosition(target,time);
        armServoRight.setPosition(target);
    }

    @Override
    public boolean atTarget() {
        return armServoLeft.atTarget();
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
        armServoLeft.update();
        armServoRight.update();
    }
    public void setMotionCoefficients(double [] vector) {
        armServoLeft.setMotionProfilerCoefficients(vector[0], vector[1], vector[2]);
        armServoRight.setMotionProfilerCoefficients(vector[0], vector[1], vector[2]);
    }

}