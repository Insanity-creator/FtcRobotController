package org.firstinspires.ftc.teamcode.codeinprogress;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.List;

public class AprilTagWebcam {

    // The processor that analyzes camera frames to detect AprilTags
    private AprilTagProcessor aprilTagProcessor;

    // The vision portal that manages the webcam stream and hardware
    private VisionPortal visionPortal;

    // A list storing all AprilTag detections found in the current frame
    private List<AprilTagDetection> detectedTags = new ArrayList<>();

    // Telemetry object used to print debug info onto the Driver Station screen
    private Telemetry telemetry;

    /**
     * Initializes the webcam, configures the AprilTag processor, and starts the camera stream.
     */
    public void init(HardwareMap hwMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        // Build the AprilTag processor with visual aids and measurement units
        aprilTagProcessor = new AprilTagProcessor.Builder()
                .setDrawTagID(true)
                .setDrawTagOutline(true)
                .setDrawAxes(true)
                .setDrawCubeProjection(true)
                .setOutputUnits(DistanceUnit.CM, AngleUnit.DEGREES)
                .build();

        // Build and start the VisionPortal using the webcam named "Scanner"
        VisionPortal.Builder builder = new VisionPortal.Builder();
        builder.setCamera(hwMap.get(WebcamName.class, "Scanner"));
        builder.setCameraResolution(new Size(640, 480));
        builder.addProcessor(aprilTagProcessor);
        builder.enableLiveView(true);

        visionPortal = builder.build();
    }

    /**
     * Refreshes the list of detected tags by grabbing the latest frame from the camera.
     */
    public void updateVision(){
        detectedTags = aprilTagProcessor.getDetections();
    }

    /**
     * Returns the full list of all detected AprilTag detections.
     */
    public List<AprilTagDetection> getDetectedTags(){
        return detectedTags;
    }

    /**
     * Filters all detected tags and returns only the ones that are AprilTag Clusters.
     */
    public List<AprilTagClusterDetection> getDetectedClusters(){
        List<AprilTagClusterDetection> clusters = new ArrayList<>();
        for(AprilTagDetection detection: detectedTags){
            if(detection instanceof AprilTagClusterDetection) {
                clusters.add((AprilTagClusterDetection) detection);
            }
        }
        return clusters;
    }

    /**
     * Corrects SDK cluster names to match your physical field tag layout.
     */
    public String getCorrectedClusterName(AprilTagClusterDetection cluster) {
        if (cluster == null || cluster.metadata == null || cluster.metadata.name == null) {
            return "";
        }
        String name = cluster.metadata.name;
        if (name.equals("BLUE SCORING")) return "BLUE AUDIENCE";
        if (name.equals("BLUE AUDIENCE")) return "BLUE SCORING";
        if (name.equals("RED SCORING")) return "RED AUDIENCE";
        if (name.equals("RED AUDIENCE")) return "RED SCORING";
        return name;
    }

    /**
     * Searches through detected clusters and returns the one matching a specific corrected name.
     */
    public AprilTagClusterDetection getClusterByName(String name) {
        for(AprilTagClusterDetection cluster: getDetectedClusters()){
            if(cluster.metadata != null && name.equals(getCorrectedClusterName(cluster))){
                return cluster;
            }
        }
        return null;
    }

    /**
     * Finds and returns the nearest cluster of any color based on distance (ftcPose.range).
     */
    public AprilTagClusterDetection getNearestCluster(){
        AprilTagClusterDetection nearest = null;
        for(AprilTagClusterDetection cluster: getDetectedClusters()){
            if(cluster.ftcPose == null){
                continue;
            }
            // Check nearest == null FIRST to avoid NullPointerException
            if(nearest == null || cluster.ftcPose.range < nearest.ftcPose.range){
                nearest = cluster;
            }
        }
        return nearest;
    }

    /**
     * Prints detailed telemetry info about a specific detection (Cluster or Single Tag Fallback) onto the Driver Station.
     */
    public void displayTelemetry(AprilTagDetection detection){
        if(detection != null){
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                telemetry.addLine(String.format("\n==== Tag Cluster (%s)", getCorrectedClusterName(cluster)));
                telemetry.addLine(String.format("Scorable: %s", isClusterScorable(cluster) ? "YES (Upright)" : "NO (Tipped)"));
                telemetry.addLine(String.format("Percent tags found: %d", cluster.percentClusterFound));
            } else if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
                telemetry.addLine(String.format("\n==== Single Tag ID (%d) [Pipe Fallback]", single.id));
            }

            if (detection.ftcPose != null) {
                telemetry.addLine(String.format("XYZ %6.1f %6.1f %6.1f  (inch)", detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z));
                telemetry.addLine(String.format("PRY %6.1f %6.1f %6.1f  (deg)", detection.ftcPose.pitch, detection.ftcPose.roll, detection.ftcPose.yaw));
                telemetry.addLine(String.format("RBE %6.1f %6.1f %6.1f  (inch, deg, deg)", detection.ftcPose.range, detection.ftcPose.bearing, detection.ftcPose.elevation));
            }
        }
    }

    /**
     * Safely closes the webcam stream when the OpMode stops.
     */
    public void stop(){
        if(visionPortal != null){
            visionPortal.close();
        }
    }

    // Camera is mounted facing upward at an angle of 20 to 30 degrees
    private static final double CAMERA_PITCH_OFFSET = 25.0;

    /**
     * Checks if a cluster is scorable (upright and not tipped over).
     * Accounts for the upward-facing camera angle and checks the true field-relative pitch.
     */
    public boolean isClusterScorable(AprilTagClusterDetection cluster) {
        if (cluster == null || cluster.ftcPose == null) {
            return false;
        }

        // Add the camera's upward offset to get the true field-relative pitch
        double fieldRelativePitch = cluster.ftcPose.pitch + CAMERA_PITCH_OFFSET;

        // An upright basket rests pointing up/back (15° to 30°).
        // When tipped, the pitch drops. We require at least 15° field-relative pitch to be scorable.
        return fieldRelativePitch >= 15.0;
    }

    // Stores the currently locked target to prevent frame-by-frame flickering
    private AprilTagClusterDetection currentLockedCluster = null;

    /**
     * Resets the target lock so the robot can re-evaluate and find a new nearest target.
     */
    public void resetTargetLock() {
        currentLockedCluster = null;
        lockedSingleTagId = -1;
    }

    /**
     * Finds the nearest Blue cluster that is upright and scorable (general).
     */
    public AprilTagClusterDetection getNearestScorableBlueCluster() {
        return getNearestScorableClusterByKeywordWithLock("BLUE");
    }

    /**
     * Finds the nearest Red cluster that is upright and scorable (general).
     */
    public AprilTagClusterDetection getNearestScorableRedCluster() {
        return getNearestScorableClusterByKeywordWithLock("RED");
    }

    /**
     * Specific target methods so you can target Blue Scoring vs Blue Audience explicitly.
     */
    public AprilTagClusterDetection getNearestScorableBlueScoring() {
        return getNearestScorableClusterByExactNameWithLock("BLUE SCORING");
    }

    public AprilTagClusterDetection getNearestScorableBlueAudience() {
        return getNearestScorableClusterByExactNameWithLock("BLUE AUDIENCE");
    }

    public AprilTagClusterDetection getNearestScorableRedScoring() {
        return getNearestScorableClusterByExactNameWithLock("RED SCORING");
    }

    public AprilTagClusterDetection getNearestScorableRedAudience() {
        return getNearestScorableClusterByExactNameWithLock("RED AUDIENCE");
    }

    /**
     * FALLBACK METHODS WITH SINGLE-TAG SUPPORT:
     * If the support pipe blocks the view at a sharp angle and prevents cluster detection,
     * these fall back to individual tags (Blue Scoring IDs: 42-45, Red Scoring IDs: 30-33).
     */
    public AprilTagDetection getNearestScorableBlueScoringWithFallback() {
        AprilTagClusterDetection cluster = getNearestScorableBlueScoring();
        if (cluster != null) {
            return cluster;
        }
        return getNearestSingleTagInRange(42, 45);
    }

    public AprilTagDetection getNearestScorableRedScoringWithFallback() {
        AprilTagClusterDetection cluster = getNearestScorableRedScoring();
        if (cluster != null) {
            return cluster;
        }
        return getNearestSingleTagInRange(30, 33);
    }

    // Stores the locked single tag ID during fallback to prevent switching back and forth
    private int lockedSingleTagId = -1;

    private AprilTagDetection getNearestSingleTagInRange(int minId, int maxId) {
        AprilTagSingleDetection bestSingle = null;

        // 1. If we already locked onto a specific single tag ID in this group, try to keep using it
        if (lockedSingleTagId >= minId && lockedSingleTagId <= maxId) {
            for (AprilTagDetection detection : detectedTags) {
                if (detection instanceof AprilTagSingleDetection) {
                    AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
                    if (single.id == lockedSingleTagId && single.ftcPose != null) {
                        return single;
                    }
                }
            }
        }

        // 2. Otherwise, find the nearest single tag in range and lock its ID
        for (AprilTagDetection detection : detectedTags) {
            if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
                if (single.id >= minId && single.id <= maxId) {
                    if (single.ftcPose != null) {
                        if (bestSingle == null || single.ftcPose.range < bestSingle.ftcPose.range) {
                            bestSingle = single;
                        }
                    }
                }
            }
        }

        if (bestSingle != null) {
            lockedSingleTagId = bestSingle.id;
        } else {
            lockedSingleTagId = -1;
        }

        return bestSingle;
    }

    /**
     * Helper method for keyword-based locking ("BLUE" or "RED").
     */
    private AprilTagClusterDetection getNearestScorableClusterByKeywordWithLock(String keyword) {
        AprilTagClusterDetection nearestNow = getNearestScorableClusterByKeyword(keyword);

        if (nearestNow == null) {
            currentLockedCluster = null;
            return null;
        }

        if (currentLockedCluster == null) {
            currentLockedCluster = nearestNow;
            return currentLockedCluster;
        }

        // Switch immediately if a new scorable target is closer
        if (!getCorrectedClusterName(nearestNow).equals(getCorrectedClusterName(currentLockedCluster))
                && (currentLockedCluster.ftcPose == null || nearestNow.ftcPose.range < currentLockedCluster.ftcPose.range)) {
            currentLockedCluster = nearestNow;
            return currentLockedCluster;
        }

        // Update pose for currently locked cluster if still scorable
        for (AprilTagClusterDetection cluster : getDetectedClusters()) {
            if (cluster.metadata != null && getCorrectedClusterName(cluster).equals(getCorrectedClusterName(currentLockedCluster))) {
                if (isClusterScorable(cluster)) {
                    currentLockedCluster = cluster;
                    return currentLockedCluster;
                }
            }
        }

        currentLockedCluster = nearestNow;
        return currentLockedCluster;
    }

    /**
     * Helper method for exact-name locking ("BLUE SCORING", etc.).
     */
    private AprilTagClusterDetection getNearestScorableClusterByExactNameWithLock(String exactName) {
        AprilTagClusterDetection nearestNow = null;
        for (AprilTagClusterDetection cluster : getDetectedClusters()) {
            if (cluster.metadata != null && getCorrectedClusterName(cluster).equals(exactName)) {
                if (isClusterScorable(cluster)) {
                    if (nearestNow == null || cluster.ftcPose.range < nearestNow.ftcPose.range) {
                        nearestNow = cluster;
                    }
                }
            }
        }

        if (nearestNow == null) {
            currentLockedCluster = null;
            return null;
        }

        if (currentLockedCluster == null || !getCorrectedClusterName(currentLockedCluster).equals(exactName)
                || (currentLockedCluster.ftcPose != null && nearestNow.ftcPose.range < currentLockedCluster.ftcPose.range)) {
            currentLockedCluster = nearestNow;
        } else {
            for (AprilTagClusterDetection cluster : getDetectedClusters()) {
                if (cluster.metadata != null && getCorrectedClusterName(cluster).equals(exactName)) {
                    if (isClusterScorable(cluster)) {
                        currentLockedCluster = cluster;
                        break;
                    }
                }
            }
        }
        return currentLockedCluster;
    }

    /**
     * Helper method that finds the nearest scorable cluster matching a keyword ("BLUE" or "RED").
     */
    private AprilTagClusterDetection getNearestScorableClusterByKeyword(String keyword) {
        AprilTagClusterDetection nearest = null;
        for (AprilTagClusterDetection cluster : getDetectedClusters()) {
            if (cluster.metadata != null && getCorrectedClusterName(cluster).contains(keyword)) {
                if (isClusterScorable(cluster)) {
                    if (nearest == null || cluster.ftcPose.range < nearest.ftcPose.range) {
                        nearest = cluster;
                    }
                }
            }
        }
        return nearest;
    }
}
