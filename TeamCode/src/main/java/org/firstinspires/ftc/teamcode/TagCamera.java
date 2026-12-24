package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.ArrayList;
import java.util.List;

/**
 * Reads the AprilTags from the Limelight 3A. If "limelight" is not in the robot configuration
 * everything still drives, just without tags.
 *
 * Limelight web page: pipeline 0, type AprilTag, family 36h11, tag size 82.55 mm (3.25 in),
 * "Full 3D" ON. No field map is needed: HiveField knows where the tags are.
 */
public final class TagCamera {

    static final int PIPELINE = 0;

    private final Limelight3A limelight;
    private double lastTimestamp = -1;
    private long captureTime = 0;
    private int tagsWithout3d = 0;
    private long lastPipelineTry = 0;
    private List<Localizer.Tag> tags = new ArrayList<>();

    TagCamera(HardwareMap hardwareMap) {
        limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        if (limelight == null) return;
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(PIPELINE);
        limelight.start();
    }

    /** Reads the newest result. Returns true only if it is a picture we have not used yet. */
    boolean poll() {
        if (limelight == null || !limelight.isConnected()) return false;
        LLResult result = limelight.getLatestResult();
        if (result == null || result.getPipelineIndex() != PIPELINE) return false;

        // The Limelight is asked more often than it takes pictures, so the same one comes back.
        double timestamp = result.getTimestamp();
        if (timestamp == 0) timestamp = result.getControlHubTimeStamp();
        if (timestamp == lastTimestamp) return false;
        lastTimestamp = timestamp;

        double ageMs = result.getStaleness() + result.getCaptureLatency() + result.getTargetingLatency();
        captureTime = System.nanoTime() - (long) (ageMs * 1e6);

        tags = new ArrayList<>();
        tagsWithout3d = 0;
        for (LLResultTypes.FiducialResult fiducial : result.getFiducialResults()) {
            Position p = fiducial.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.INCH);
            if (p.z > 0) {
                tags.add(new Localizer.Tag(fiducial.getFiducialId(), p.x, p.y, p.z));
            } else {
                tagsWithout3d++;
            }
        }
        return true;
    }

    /** During INIT only: a Limelight that was still starting up missed the pipeline switch, so ask again. */
    void checkPipeline() {
        if (limelight == null || !limelight.isConnected()) return;
        long now = System.nanoTime();
        if (limelight.getLatestResult().getPipelineIndex() != PIPELINE && now - lastPipelineTry > 1_000_000_000L) {
            lastPipelineTry = now;
            limelight.pipelineSwitch(PIPELINE);
        }
    }

    List<Localizer.Tag> getTags() {
        return tags;
    }

    /** When the last picture was taken, on the System.nanoTime() clock. */
    long getCaptureTime() {
        return captureTime;
    }

    String getProblem() {
        if (limelight == null) return "NOT IN CONFIG (add \"limelight\")";
        if (!limelight.isConnected()) return "NOT CONNECTED (still starting? USB?)";
        if (limelight.getLatestResult().getPipelineIndex() != PIPELINE) return "WRONG PIPELINE (needs " + PIPELINE + ")";
        if (tagsWithout3d > 0) return "turn on FULL 3D in the Limelight pipeline";
        return null;
    }

    void stop() {
        if (limelight != null) limelight.stop();
    }
}
