package org.firstinspires.ftc.teamcode.AppliedFinalProject;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.MecanumDrive;

public class Robot {
    private MecanumDrive drive;
    private Shooter shooter;

    private Pose2d lastPose;
    private long lastTimeNanos;

    public Robot(HardwareMap hardwareMap) { 
        this.drive = new MecanumDrive(hardwareMap, new Pose2d(0.0, 0.0, 0.0));
        this.shooter = new Shooter(hardwareMap);
    }

    public void init() {
        shooter.init();
    }

    /**
     * Main percycle update: refresh drive localization, estimate speed, and run shooter planner.
     */
    public void update() {
        drive.updatePoseEstimate();

        Pose2d pose = drive.localizer.getPose();

        double speedInS = estimateSpeed(pose);

        shooter.update(pose, speedInS);
    }

    /**
     Estimate robot translational speed in in/s from pose differences.
     */
    private double estimateSpeed(Pose2d pose) {
        long now = System.nanoTime();

        if (lastPose == null || lastTimeNanos == 0L) {
            lastPose = pose;
            lastTimeNanos = now;
            return 0.0;
        }

        double dt = (now - lastTimeNanos) / 1e9;
        if (dt <= 1e-3) {
            return 0.0;
        }

        double dx = pose.position.x - lastPose.position.x;
        double dy = pose.position.y - lastPose.position.y;

        lastPose = pose;
        lastTimeNanos = now;

        return Math.hypot(dx, dy) / dt;
    }
}