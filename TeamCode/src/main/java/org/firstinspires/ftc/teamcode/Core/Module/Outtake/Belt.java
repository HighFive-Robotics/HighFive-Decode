package org.firstinspires.ftc.teamcode.Core.Module.Outtake;

import static org.firstinspires.ftc.teamcode.Constants.DeviceNames.beltMotorName;
import static org.firstinspires.ftc.teamcode.Constants.OuttakeConstants.Belt.BeltPositions.beltCollect;
import static org.firstinspires.ftc.teamcode.Constants.OuttakeConstants.Belt.BeltPositions.beltUp;
import static org.firstinspires.ftc.teamcode.Constants.OuttakeConstants.Belt.beltPIDCoefficients;
import static org.firstinspires.ftc.teamcode.Constants.OuttakeConstants.Belt.gravityGain;
import static org.firstinspires.ftc.teamcode.Constants.OuttakeConstants.Belt.maxPowerDown;
import static org.firstinspires.ftc.teamcode.Constants.OuttakeConstants.Belt.maxPowerUp;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Core.Hardware.HighModule;
import org.firstinspires.ftc.teamcode.Core.Hardware.HighMotor;

public class Belt extends HighModule {

    public HighMotor beltMotor;
    ElapsedTime timerToResetEnc = new ElapsedTime();
    public States state = States.Collect;
    public double currentPosition = 0;
    public enum States {
        Collect,
        Up,
        Reset
    }

    public Belt(HardwareMap hardwareMap){
        beltMotor = new HighMotor(hardwareMap.get(DcMotorEx.class, beltMotorName), HighMotor.RunMode.PID, false, true, true, false);
        beltMotor.setPIDCoefficients(beltPIDCoefficients.p, beltPIDCoefficients.i, beltPIDCoefficients.d, gravityGain, HighMotor.FeedForwardType.Lift);
        beltMotor.setTarget(0);
        beltMotor.setTolerance(20);
    }

    public void setState(States state) {
        this.state = state;
        switch (state) {
            case Collect:
                beltMotor.setTarget(beltCollect);
                beltMotor.setMaxPIDPower(maxPowerDown);
                break;
            case Up:
                beltMotor.setTarget(beltUp);
                beltMotor.setMaxPIDPower(maxPowerUp);
                break;
            case Reset:
                power = -1;
                beltMotor.setRunMode(HighMotor.RunMode.Standard);
                motorsSetPower(power);
                break;
        }
    }

    public void resetEnc() {
        motorsSetPower(0);
        beltMotor.setTarget(0);
        beltMotor.resetMotor();
        beltMotor.resetPID();
        state = States.Collect;
    }

    public void setTarget(double target) {
        beltMotor.setTarget(target);
    }

    public boolean atTarget() {
        return beltMotor.atTarget();
    }

    public double getTarget() {
        return beltMotor.getTarget();
    }

    public double getCurrentPosition() {
        return currentPosition;
    }

    public double getPower(double currentPosition) {
        return beltMotor.getPower();
    }

    public States getState() {
        return state;
    }

    @Override
    public void update() {
        currentPosition = beltMotor.getCurrentPosition();
        beltMotor.update();
    }



    public void motorsSetPower(double power){
        beltMotor.setPower(power);
    }
}