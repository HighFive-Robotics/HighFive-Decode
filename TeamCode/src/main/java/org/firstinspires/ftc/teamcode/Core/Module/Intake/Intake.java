package org.firstinspires.ftc.teamcode.Core.Module.Intake;

import static org.firstinspires.ftc.teamcode.Constants.DeviceNames.intakeMotorName;
import static org.firstinspires.ftc.teamcode.Constants.DeviceNames.intakeServoName;
import static org.firstinspires.ftc.teamcode.Constants.IntakeConstants.ActiveIntake.collectPower;
import static org.firstinspires.ftc.teamcode.Constants.IntakeConstants.ActiveIntake.pushPower;
import static org.firstinspires.ftc.teamcode.Constants.IntakeConstants.ActiveIntake.spitPower;
import static org.firstinspires.ftc.teamcode.Constants.IntakeConstants.ActiveIntake.waitPower;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Core.Hardware.HighModule;
import org.firstinspires.ftc.teamcode.Core.Hardware.HighMotor;
import org.firstinspires.ftc.teamcode.Core.Hardware.HighServo;

public class Intake extends HighModule {

    public static States state = States.Wait;
    public HighServo intakeServo;
    public HighMotor intakeMotor;
    private double powerServo = waitPower;
    private double powerMotor = waitPower;

    public enum States {
        Collect,
        Wait,
        Spit,
        PushOne,
        Push
    }

    public Intake(HardwareMap hardwareMap) {
        intakeServo = new HighServo(hardwareMap.get(CRServo.class, intakeServoName), HighServo.RunMode.ContinuousRotation);
        intakeMotor = new HighMotor(hardwareMap.get(DcMotorEx.class, intakeMotorName), HighMotor.RunMode.Standard, false, false);
        powerServo = waitPower;
        powerMotor = waitPower;
        intakeServo.setPower(powerServo);
        intakeMotor.setPower(powerMotor);
    }

    public void setState(States state) {
        Intake.state = state;
        switch (state) {
            case Collect:
                powerServo = collectPower;
                powerMotor = collectPower;
                break;
            case Wait:
                powerServo = waitPower;
                powerMotor = waitPower;
                break;
            case Spit:
                powerServo = spitPower;
                powerMotor = spitPower;
                break;
            case Push:
                powerServo = spitPower;
                powerMotor = pushPower;
                break;
            case PushOne:
                powerServo = collectPower;
                powerMotor = pushPower;
                break;
        }
    }

    public States getState() {
        return state;
    }

    @Override
    public void update() {
        intakeServo.setPower(powerServo);
        intakeMotor.setPower(powerMotor);
        intakeServo.update();
        intakeMotor.update();
    }
}