package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.Constants.DeviceNames.pinPointName;
import static org.firstinspires.ftc.teamcode.Constants.DeviceNames.rightBackMotorName;
import static org.firstinspires.ftc.teamcode.Constants.DeviceNames.rightFrontMotorName;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.geometry.Pose;
import com.pedropathing.control.FilteredPIDFCoefficients;
import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.constants.PinpointConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDCoefficients;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {

    @Config
    public static class Globals {
        public static double voltage = 12.0;
        public static boolean afterAuto = false;
        public static Pose finalAutoPose = new Pose(6, 6   , 0);
        public static Color autoColor = Color.Red;
        public static Case randomizedCase = Case.None;
    }

    public enum Case {
        GPP,
        PGP,
        PPG,
        None
    }

    public enum Color {
        Blue,
        Yellow,
        Red,
        Green,
        Purple,
        None
    }

    public static class DeviceNames {
        public static String leftFrontMotorName = "LFM";
        public static String leftBackMotorName = "LBM";
        public static String rightFrontMotorName = "RFM";
        public static String rightBackMotorName = "RBM";
        public static String liftMotorName = "LM";
        public static String intakeMotorName = "IM";
        public static String beltMotorName = "BM";
        public static String intakeServoName = "IS";
        public static String armLeftIntakeServoName = "AIL";
        public static String armRightIntakeServoName = "AIR";
        public static String clawLeftServoName = "CL";
        public static String clawRightServoName = "CR";
        public static String pinPointName = "odo";
    }

    public static class OuttakeConstants {
        @Config
        public static class Lift {
            public static PIDCoefficients liftPIDCoefficientsUp = new PIDCoefficients(0.012, 0, 0.00001);
            public static PIDCoefficients liftPIDCoefficientsDown = new PIDCoefficients(0.0004, 0, 0.000002);
            public static double gravityGain = 0.00005;
            public static double maxCurrentDrawn = 5;

            @Config
            public static class LiftPositions {
                public static double liftCollect = 0, liftFlower = 1000;//1100 max
            }
        }

        @Config
        public static class Claw {
            public static double clawClosePose = 0.73;
            public static double clawOpenPose = 0.35;
        }

        @Config
        public static class Belt {
            public static PIDCoefficients beltPIDCoefficients = new PIDCoefficients(0.012, 0, 0.00001);
            public static double gravityGain = 0.00005;
            public static double maxPowerUp = 0.75;
            public static double maxPowerDown = 0.5;

            @Config
            public static class BeltPositions {
                public static double beltCollect = 0, beltUp = -3200;//-3250 max
            }
        }
    }

    public static class IntakeConstants {
        @Config
        public static class ArmIntake {
            public static double collectPose = 0.09;
            public static double stemPose = 0.2;
            public static double flowerPose = 0.1;
            public static double waitPose = 0.25;
            public static double initPose = 0.73;
        }

        @Config
        public static class ActiveIntake {
            public static double collectPower = 1;
            public static double pushPower = -0.2;
            public static double spitPower = -1;
            public static double waitPower = 0;
        }
    }

    @Config
    public static class CameraConstants {
        public static double xOffset = 0, yOffset = 0;
        public static double toleranceTurretDeg = 1;
    }


    public static PathConstraints pathConstraints = new PathConstraints(0.99, 100, 1, 1);

    public static FollowerConstants FConstants = new FollowerConstants()
            .holdPointHeadingScaling(1)
            .mass(9.5)
            .forwardZeroPowerAcceleration(-42.1108127)
            .lateralZeroPowerAcceleration(-57.5927029)
            .useSecondaryTranslationalPIDF(false)
            .useSecondaryHeadingPIDF(false)
            .useSecondaryDrivePIDF(true)
            .translationalPIDFCoefficients(new PIDFCoefficients(0.125, 0, 0.0175, 0))
            .headingPIDFCoefficients(new PIDFCoefficients(2, 0, 0.15, 0))
            .secondaryHeadingPIDFCoefficients(new PIDFCoefficients(2.5, 0, 0.07, 0))
            .drivePIDFCoefficients(new FilteredPIDFCoefficients(0.1, 0, 0.001, 0.6, 0.01))
            .secondaryDrivePIDFCoefficients(new FilteredPIDFCoefficients(0.01, 0, 0.0001, 0.6, 0.01))
            .centripetalScaling(0.0004);

    public static MecanumConstants driveConstants = new MecanumConstants()
            .maxPower(1)
            .rightFrontMotorName(rightFrontMotorName)
            .rightRearMotorName(rightBackMotorName)
            .leftRearMotorName(DeviceNames.leftBackMotorName)
            .leftFrontMotorName(DeviceNames.leftFrontMotorName)
            .leftFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
            .leftRearMotorDirection(DcMotorSimple.Direction.REVERSE)
            .rightFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
            .rightRearMotorDirection(DcMotorSimple.Direction.FORWARD)
            .xVelocity(83.374840)
            .yVelocity(70.516368);

    public static PinpointConstants localizerConstants = new PinpointConstants()
            .distanceUnit(DistanceUnit.MM)
            .forwardPodY(0)
            .strafePodX(-16)
            .hardwareMapName(pinPointName)
            .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD)
            .forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD)
            .strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection.REVERSED);

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(FConstants, hardwareMap)
                .pinpointLocalizer(localizerConstants)
                .pathConstraints(pathConstraints)
                .mecanumDrivetrain(driveConstants)
                .build();
    }
}

