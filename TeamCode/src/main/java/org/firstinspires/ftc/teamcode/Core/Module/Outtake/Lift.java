package org.firstinspires.ftc.teamcode.Core.Module.Outtake;

import static org.firstinspires.ftc.teamcode.Constants.DeviceNames.liftMotorName;
import static org.firstinspires.ftc.teamcode.Constants.OuttakeConstants.Lift.LiftPositions.liftCollect;
import static org.firstinspires.ftc.teamcode.Constants.OuttakeConstants.Lift.LiftPositions.liftFlower;
import static org.firstinspires.ftc.teamcode.Constants.OuttakeConstants.Lift.gravityGain;
import static org.firstinspires.ftc.teamcode.Constants.OuttakeConstants.Lift.liftPIDCoefficientsDown;
import static org.firstinspires.ftc.teamcode.Constants.OuttakeConstants.Lift.liftPIDCoefficientsUp;
import static org.firstinspires.ftc.teamcode.Constants.OuttakeConstants.Lift.maxCurrentDrawn;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.Core.Hardware.HighModule;
import org.firstinspires.ftc.teamcode.Core.Hardware.HighMotor;

public class Lift extends HighModule {

    public HighMotor liftMotor;
    boolean shouldResetEnc = false;
    private double power = 0;
    private boolean newTarget = false;
    ElapsedTime timerToResetEnc = new ElapsedTime();
    public States state = States.Collect;
    public double currentPosition = 0;
    public enum States {
        Collect,
        Low,
        High,
        Stem,
        Flower,
        Reset
    }

    public Lift(HardwareMap hardwareMap){
        liftMotor = new HighMotor(hardwareMap.get(DcMotorEx.class, liftMotorName), HighMotor.RunMode.PID, false, true, true, false);
        liftMotor.setPIDCoefficients(liftPIDCoefficientsUp.p, liftPIDCoefficientsUp.i, liftPIDCoefficientsUp.d, gravityGain, HighMotor.FeedForwardType.Lift);
        liftMotor.setTarget(0);
        liftMotor.setTolerance(20);
    }

    public void setState(States state) {
        this.state = state;
        newTarget = true;
        switch (state) {
            case Collect:
                power = -0.9;
                motorsSetPower(power);
                liftMotor.setRunMode(HighMotor.RunMode.Standard);
                liftMotor.setTarget(liftCollect);
                break;
            case Flower:
                liftMotor.setTarget(liftFlower);
                break;
            case Reset:
                power = -1;
                liftMotor.setRunMode(HighMotor.RunMode.Standard);
                motorsSetPower(power);
                break;
        }
    }

    public void resetEnc() {
        motorsSetPower(0);
        liftMotor.setTarget(0);
        liftMotor.resetMotor();
        liftMotor.resetPID();
        state = States.Collect;
    }

    @Override
    public void setTarget(double target) {
        liftMotor.setTarget(target);
    }

    @Override
    public boolean atTarget() {
        return liftMotor.atTarget();
    }

    public double getTarget() {
        return liftMotor.getTarget();
    }

    public double getCurrentPosition() {
        return currentPosition;
    }

    public double getPower(double currentPosition) {
        return liftMotor.getPower();
    }

    public States getState() {
        return state;
    }

    @Override
    public void update() {
        currentPosition = liftMotor.getCurrentPosition();
        if (state != States.Reset) {
            if (liftMotor.getCurrentDrawn() * (12.0 / Constants.Globals.voltage) >= (maxCurrentDrawn) && currentPosition <= 20 && liftMotor.getRunMode() == HighMotor.RunMode.Standard) {
                power = 0;
                motorsSetPower(power);
                shouldResetEnc = true;
                timerToResetEnc.reset();
            }
            if (timerToResetEnc.milliseconds() >= 100 && shouldResetEnc && liftMotor.getCurrentDrawn() <= 2) {
                shouldResetEnc = false;
                liftMotor.setPIDCoefficients(liftPIDCoefficientsUp.p, liftPIDCoefficientsUp.i, liftPIDCoefficientsUp.d, gravityGain, HighMotor.FeedForwardType.Lift,1);
                liftMotor.setRunMode(HighMotor.RunMode.PID);
                resetEnc();
            }
            if (newTarget) {
                if (currentPosition > getTarget())
                    liftMotor.setPIDCoefficients(liftPIDCoefficientsDown.p, liftPIDCoefficientsDown.i, liftPIDCoefficientsDown.d, gravityGain, HighMotor.FeedForwardType.Lift,1);
                else
                    liftMotor.setPIDCoefficients(liftPIDCoefficientsUp.p, liftPIDCoefficientsUp.i, liftPIDCoefficientsUp.d, gravityGain, HighMotor.FeedForwardType.Lift,1);
            }
            if (liftMotor.getRunMode() == HighMotor.RunMode.PID) {
                power = liftMotor.getPower();
                motorsSetPower(power);
            }
        }
        liftMotor.update();
    }

    public void motorsSetPower(double power){
        liftMotor.setPower(power);
    }
}