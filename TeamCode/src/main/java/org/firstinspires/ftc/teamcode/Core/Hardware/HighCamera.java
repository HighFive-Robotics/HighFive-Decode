//package org.firstinspires.ftc.teamcode.Core.Hardware;
//
//import static org.firstinspires.ftc.teamcode.Constants.DeviceNames.cameraName;
//
//import androidx.annotation.NonNull;
//
//import com.pedropathing.ftc.PoseConverter;
//import com.pedropathing.geometry.Pose;
//import com.qualcomm.hardware.limelightvision.LLResult;
//import com.qualcomm.hardware.limelightvision.LLResultTypes;
//import com.qualcomm.hardware.limelightvision.Limelight3A;
//import com.qualcomm.robotcore.hardware.HardwareMap;
//import com.qualcomm.robotcore.hardware.IMU;
//
//import org.firstinspires.ftc.robotcore.external.Telemetry;
//import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
//import org.firstinspires.ftc.teamcode.Constants;
//
//import java.util.List;
//
//public class HighCamera {
//    public enum Pipelines {
//        AprilTagId(0),
//        AprilTagLocation(1),
//        BallDetection(9);
//
//        final int pipelineNumber;
//        Pipelines(int pipelineNumber) {
//            this.pipelineNumber = pipelineNumber;
//        }
//        int getPipelineNumber() { return pipelineNumber; }
//    }
//
//    public Limelight3A ll;
//    Pipelines pipeline;
//
//    public HighCamera(@NonNull HardwareMap hardwareMap, @NonNull Pipelines pipeline) {
//        ll = hardwareMap.get(Limelight3A.class, cameraName);
//        ll.setPollRateHz(100);
//        setPipeline(pipeline);
//    }
//
//    public void startCapture() {
//        ll.start();
//    }
//
//    public void stopCapture() {
//        ll.stop();
//    }
//
//    public void pauseCapture() {
//        ll.pause();
//    }
//
//    public void setPipeline(@NonNull Pipelines pipeline) {
//        if (this.pipeline == pipeline) return;
//        ll.pipelineSwitch(pipeline.getPipelineNumber());
//        this.pipeline = pipeline;
//    }
//
//    public LLResult getResult() {
//        LLResult result = ll.getLatestResult();
//        if (result != null && result.isValid()) {
//            return result;
//        } else return null;
//    }
//
//    public int getAprilTagId() {
//        if (pipeline != Pipelines.AprilTagId) setPipeline(Pipelines.AprilTagId);
//        LLResult result = getResult();
//        if (resultIsValid(result)) {
//            List<LLResultTypes.FiducialResult> aprilTags = result.getFiducialResults();
//            if (!aprilTags.isEmpty()) {
//                return aprilTags.get(0).getFiducialId();
//            }
//        }
//        return -1;
//    }
//
//    public int getAprilTagIdLocation() {
//        if (pipeline != Pipelines.AprilTagLocation) setPipeline(Pipelines.AprilTagLocation);
//        LLResult result = getResult();
//        if (resultIsValid(result)) {
//            List<LLResultTypes.FiducialResult> aprilTags = result.getFiducialResults();
//            if (!aprilTags.isEmpty()) {
//                return aprilTags.get(0).getFiducialId();
//            }
//        }
//        return -1;
//    }
//
//    public Constants.Case getMotif() {
//        int id = getAprilTagId();
//        switch (id) {
//            case 21:
//                return Constants.Case.GPP;
//            case 22:
//                return Constants.Case.PGP;
//            case 23:
//                return Constants.Case.PPG;
//            default:
//                return Constants.Case.None;
//        }
//    }
//
//    public Pose getAprilTagPose() {
//        if (pipeline != Pipelines.AprilTagLocation) setPipeline(Pipelines.AprilTagLocation);
//        LLResult result = getResult();
//        if (resultIsValid(result)) {
//            List<LLResultTypes.FiducialResult> results = result.getFiducialResults();
//            if (!results.isEmpty()) {
//                LLResultTypes.FiducialResult fr = results.get(0);
//                double poseX = fr.getRobotPoseTargetSpace().getPosition().z * 39.37;
//                double poseY = -fr.getRobotPoseTargetSpace().getPosition().x * 39.37;
//                double poseHeading = Math.toRadians(-fr.getRobotPoseTargetSpace().getOrientation().getYaw());
//                return new Pose(poseX, poseY, poseHeading);
//            }
//        }
//        return null;
//    }
//
//    public Double getHorizontalOffset() {
//        if (pipeline != Pipelines.AprilTagLocation) setPipeline(Pipelines.AprilTagLocation);
//        LLResult result = getResult();
//        if (resultIsValid(result)) {
//            return result.getTx();
//        }
//        return null;
//    }
//
//    public Pose getAprilTagPose(double heading) {
//        if (pipeline != Pipelines.AprilTagLocation) setPipeline(Pipelines.AprilTagLocation);
//        ll.updateRobotOrientation(heading);
//        LLResult result = getResult();
//        if (resultIsValid(result)) {
//            List<LLResultTypes.FiducialResult> results = result.getFiducialResults();
//            if (!results.isEmpty()) {
//                LLResultTypes.FiducialResult fr = results.get(0);
//                double poseX = -fr.getRobotPoseTargetSpace().getPosition().x * 39.37;
//                double poseY = fr.getRobotPoseTargetSpace().getPosition().z * 39.37;
//                double poseHeading = Math.toRadians(-fr.getRobotPoseTargetSpace().getOrientation().getYaw());
//                return new Pose(poseX, poseY, poseHeading);
//            }
//        }
//        return null;
//    }
//
//    public void getMt1Location(double heading, Telemetry telemetry) {
//        if (pipeline != Pipelines.AprilTagLocation) setPipeline(Pipelines.AprilTagLocation);
//        ll.updateRobotOrientation(heading);
//        LLResult result = getResult();
//        if (result != null && result.isValid()) {
//            Pose3D botpose = result.getBotpose();
//            if (botpose != null) {
//                double x = botpose.getPosition().x;
//                double y = botpose.getPosition().y;
//                telemetry.addData("MT1 Location", "(" + x + ", " + y + ")");
//            }
//        }
//    }
//
//    public Pose getMegaTagFieldPose() {
//        if (pipeline != Pipelines.AprilTagLocation) setPipeline(Pipelines.AprilTagLocation);
//        LLResult result = getResult();
//        if (result != null) {
//            Pose3D mt1 = result.getBotpose();
//            if (mt1 != null) {
//                // Convert meters to inches and shift the center (0,0) to the corner (0,0) by adding 72
//                double xInches = (mt1.getPosition().x * 39.3701) + 72.0;
//                double yInches = (mt1.getPosition().y * 39.3701) + 72.0;
//                double headingRadians = Math.toRadians(mt1.getOrientation().getYaw());
//
//                return new Pose(xInches, yInches, headingRadians);
//            }
//        }
//        return null;
//    }
//
//    public Pose getMegaTagFieldPose(double heading) {
//        if (pipeline != Pipelines.AprilTagLocation) setPipeline(Pipelines.AprilTagLocation);
//        ll.updateRobotOrientation(heading + 90);
//        LLResult result = getResult();
//        if (result != null) {
//            Pose3D mt1 = result.getBotpose_MT2();
//            if (mt1 != null) {
//                // Convert meters to inches and shift the center (0,0) to the corner (0,0) by adding 72
//                double xInches = (mt1.getPosition().x * 39.3701) + 72.0;
//                double yInches = -(mt1.getPosition().y * 39.3701) + 72.0;
//                double headingRadians = Math.toRadians(mt1.getOrientation().getYaw());
//                return new Pose(xInches, yInches, headingRadians);
//            }
//        }
//        return null;
//    }
//    public double[] getBallData() {
//        if (pipeline != Pipelines.BallDetection) setPipeline(Pipelines.BallDetection);
//        LLResult result = ll.getLatestResult();
//        if (result != null) {
//            double[] pythonOutput = result.getPythonOutput();
//            if (pythonOutput != null && pythonOutput.length >= 4) {
//                return pythonOutput;
//            }
//        }
//        return null;
//    }
//
//    public boolean hasTarget() {
//        return getBallData() != null;
//    }
//
//    public Constants.Color getBallColor() {
//        double[] data = getBallData();
//        if (data == null || data.length < 4) return Constants.Color.None;
//        return data[3] == 1.0 ? Constants.Color.Green : Constants.Color.Purple;
//    }
//
//    public String getBallColorData(double id) {
//        return id == 1.0 ? "Green" : "Purple";
//    }
//
//    public Pose getBallPose(Pose robotPose) {
//        double[] data = getBallData();
//        if (data == null || data.length < 3 || (data[0] == 0 && data[1] == 0))return null;
//
//        double x_robot = data[0];
//        double y_robot = data[1];
//        double heading_offset = data[2];
//        double robotHeading = robotPose.getHeading();
//        if(y_robot <=  -2.5) y_robot+= -2;
//        if(x_robot >=  3)  x_robot += 7;
//        double fieldX = robotPose.getX() + (x_robot * Math.cos(robotHeading)) - (y_robot * Math.sin(robotHeading));
//        double fieldY = robotPose.getY() + (x_robot * Math.sin(robotHeading)) + (y_robot * Math.cos(robotHeading));
//        double fieldHeading = robotHeading + heading_offset;
//
//        return new Pose(fieldX, fieldY, fieldHeading);
//    }
//
//    public String getBallInfo() {
//        double[] data = getBallData();
//        if (data == null || data.length < 4) {
//            return "No Ball Target Detected";
//        }
//        return String.format("FORWARD(X): %.2f STRAFE(Y): %.2f HEADING: %.2f Color: %s",
//                data[0], data[1], data[2], getBallColorData(data[3]));
//    }
//
//    public boolean motifIsValid(Constants.Case motif) {
//        return motif != Constants.Case.None;
//    }
//
//    public boolean resultIsValid(LLResult result) {
//        return result != null && result.isValid();
//    }
//}