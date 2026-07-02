package org.firstinspires.ftc.teamcode.subsystems;

import android.util.Size;

import com.bylazar.camerastream.PanelsCameraStream;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.FocusControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.configs.RobotHardware;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;
import java.util.concurrent.TimeUnit;


// 20 = blue goal, 24 = red goal
@Configurable
public class Vision {
    private AprilTagProcessor processor;
    private VisionPortal portal;

    public static final int BLUE_GOAL_TAG = 20;
    public static final int RED_GOAL_TAG = 24;

    public static int MAX_FPS = 15;
    public static int EXPOSURE_MS = 5;
    public static int GAIN = 80;
    public static boolean LOCK_FOCUS = true;
    public static double FOCUS_LENGTH = 0;
    public static boolean USE_MJPEG = false;

    public static double SEARCH_DECIMATION = 2.0;
    public static double TRACK_DECIMATION = 3.0;
    public static double TRACK_DECIMATION_RANGE_M = 2.2;

    public static double TARGET_FILTER_ALPHA = 0.72;
    public static double MAX_ACCEPTED_JUMP_DEG = 12.0;
    public static double TARGET_LOST_TIMEOUT_MS = 180.0;
    public static double MIN_DECISION_MARGIN = 0.0;

    private AprilTagDetection lastDetection;
    private double filteredBearingDeg;
    private double lastAppliedDecimation = -1;
    private long lastLockNanoTime;

    public Vision(RobotHardware hw) {
        processor = new AprilTagProcessor.Builder()
                .setDrawTagID(true)
                .setDrawTagOutline(true)
                .setDrawAxes(false)
                .setDrawCubeProjection(false)
                .setOutputUnits(DistanceUnit.METER, AngleUnit.RADIANS)
                .build();

        VisionPortal.Builder builder = new VisionPortal.Builder()
                .setCamera(hw.vision)
                .setCameraResolution(new Size(640, 480))
                .addProcessor(processor);

        if (USE_MJPEG) {
            builder.setStreamFormat(VisionPortal.StreamFormat.MJPEG);
        }

        portal = builder.build();

        setDecimation(SEARCH_DECIMATION);

        while (portal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            // wait for camera to be ready
        }

        applyCameraControls();

        PanelsCameraStream.INSTANCE.startStream(portal, MAX_FPS);
    }

    public List<AprilTagDetection> getDetections() {
        return processor.getDetections();
    }

    // check if a specific goal tag is visible
    public boolean isTagVisible(int tagId) {
        return getTagById(tagId) != null;
    }

    // returns 0 if tag not visible.
    public double getTagBearing(int tagId) {
        TrackedTarget target = trackTag(tagId);
        if (target == null) return 0;
        return target.bearingDeg;
    }

    public double getTagRange(int tagId) {
        AprilTagDetection tag = getTagById(tagId);
        if (tag == null) return -1;
        return tag.ftcPose.range;
    }

    public double getTagYaw(int tagId) {
        AprilTagDetection tag = getTagById(tagId);
        if (tag == null) return 0;
        return Math.toDegrees(tag.ftcPose.yaw);
    }

    public AprilTagDetection getTagById(int tagId) {
        List<AprilTagDetection> detections = getDetections();
        for (AprilTagDetection detection : detections) {
            if (isUsableDetection(detection, tagId)) {
                return detection;
            }
        }
        return null;
    }

    public TrackedTarget trackTag(int tagId) {
        boolean acceptedFreshFrame = false;
        List<AprilTagDetection> freshDetections = processor.getFreshDetections();

        if (freshDetections != null) {
            AprilTagDetection tag = getBestTag(tagId, freshDetections);
            if (tag != null && acceptTag(tag)) {
                acceptedFreshFrame = true;
            }
        }

        if (lastDetection == null || getLockAgeMs() > TARGET_LOST_TIMEOUT_MS) {
            lastDetection = null;
            setDecimation(SEARCH_DECIMATION);
            return null;
        }

        double rangeM = lastDetection.ftcPose.range;
        setDecimation(rangeM <= TRACK_DECIMATION_RANGE_M ? TRACK_DECIMATION : SEARCH_DECIMATION);

        return new TrackedTarget(
                lastDetection,
                filteredBearingDeg,
                rangeM,
                Math.toDegrees(lastDetection.ftcPose.bearing),
                Math.toDegrees(lastDetection.ftcPose.yaw),
                getLockAgeMs(),
                acceptedFreshFrame
        );
    }

    // get the goal tag ID based on alliance color
    // TODO: we need to have a way to set alliance (manual for now via controller)
    public int getGoalTagId(boolean isRedAlliance) {
        return isRedAlliance ? RED_GOAL_TAG : BLUE_GOAL_TAG;
    }

    public void stop() {
        if (portal != null) {
            portal.close();
        }
    }

    private void applyCameraControls() {
        ExposureControl exp = portal.getCameraControl(ExposureControl.class);
        if (exp != null) {
            exp.setMode(ExposureControl.Mode.Manual);
            long minExposure = exp.getMinExposure(TimeUnit.MILLISECONDS);
            long maxExposure = exp.getMaxExposure(TimeUnit.MILLISECONDS);
            long exposure = (long) Range.clip(EXPOSURE_MS, minExposure, maxExposure);
            exp.setExposure(exposure, TimeUnit.MILLISECONDS);
        }

        GainControl gain = portal.getCameraControl(GainControl.class);
        if (gain != null) {
            int clippedGain = Range.clip(GAIN, gain.getMinGain(), gain.getMaxGain());
            gain.setGain(clippedGain);
        }

        FocusControl focus = portal.getCameraControl(FocusControl.class);
        if (LOCK_FOCUS && focus != null && focus.isModeSupported(FocusControl.Mode.Fixed)) {
            focus.setMode(FocusControl.Mode.Fixed);
            if (FOCUS_LENGTH > 0 && focus.isFocusLengthSupported()) {
                double focusLength = Range.clip(
                        FOCUS_LENGTH,
                        focus.getMinFocusLength(),
                        focus.getMaxFocusLength()
                );
                focus.setFocusLength(focusLength);
            }
        }
    }

    private AprilTagDetection getBestTag(int tagId, List<AprilTagDetection> detections) {
        AprilTagDetection best = null;
        for (AprilTagDetection detection : detections) {
            if (!isUsableDetection(detection, tagId)) continue;
            if (best == null || detection.decisionMargin > best.decisionMargin) {
                best = detection;
            }
        }
        return best;
    }

    private boolean isUsableDetection(AprilTagDetection detection, int tagId) {
        return detection.id == tagId
                && detection.metadata != null
                && detection.ftcPose != null
                && detection.decisionMargin >= MIN_DECISION_MARGIN;
    }

    private boolean acceptTag(AprilTagDetection tag) {
        double rawBearingDeg = Math.toDegrees(tag.ftcPose.bearing);
        long now = System.nanoTime();

        if (lastDetection == null || getLockAgeMs(now) > TARGET_LOST_TIMEOUT_MS) {
            filteredBearingDeg = rawBearingDeg;
        } else {
            double jumpDeg = Math.abs(angleDeltaDeg(rawBearingDeg, filteredBearingDeg));
            if (jumpDeg > MAX_ACCEPTED_JUMP_DEG) {
                return false;
            }
            filteredBearingDeg += angleDeltaDeg(rawBearingDeg, filteredBearingDeg) * TARGET_FILTER_ALPHA;
        }

        lastDetection = tag;
        lastLockNanoTime = now;
        return true;
    }

    private double getLockAgeMs() {
        return getLockAgeMs(System.nanoTime());
    }

    private double getLockAgeMs(long now) {
        return (now - lastLockNanoTime) / 1_000_000.0;
    }

    private double angleDeltaDeg(double target, double current) {
        double delta = target - current;
        while (delta > 180) delta -= 360;
        while (delta < -180) delta += 360;
        return delta;
    }

    private void setDecimation(double decimation) {
        if (lastAppliedDecimation == decimation) return;
        processor.setDecimation((float) decimation);
        lastAppliedDecimation = decimation;
    }

    public static class TrackedTarget {
        public final AprilTagDetection detection;
        public final double bearingDeg;
        public final double rangeM;
        public final double rawCameraBearingDeg;
        public final double yawDeg;
        public final double ageMs;
        public final boolean fresh;

        private TrackedTarget(
                AprilTagDetection detection,
                double bearingDeg,
                double rangeM,
                double rawCameraBearingDeg,
                double yawDeg,
                double ageMs,
                boolean fresh
        ) {
            this.detection = detection;
            this.bearingDeg = bearingDeg;
            this.rangeM = rangeM;
            this.rawCameraBearingDeg = rawCameraBearingDeg;
            this.yawDeg = yawDeg;
            this.ageMs = ageMs;
            this.fresh = fresh;
        }
    }
}
