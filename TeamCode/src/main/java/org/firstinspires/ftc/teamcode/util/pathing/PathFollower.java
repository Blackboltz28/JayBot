package org.firstinspires.ftc.teamcode.util.pathing;

import org.firstinspires.ftc.teamcode.util.pathing.types.Bezier;
import org.firstinspires.ftc.teamcode.util.pathing.types.TrajectoryType;
import org.firstinspires.ftc.teamcode.util.types.Pose;

import java.util.ArrayList;

public class PathFollower {
    private ArrayList<Trajectory> trajectories = new ArrayList<>();
    private double resolution;
    private double moveSpeed, turnSpeed;
    private Pose maxVelocity, maxAcceleration;
    private Pose start;
    private Trajectory currentTrajectory;
    private int trajectoryIndex;

    public PathFollower(double resolution, Pose start, double moveSpeed, double turnSpeed, Pose maxVelocity, Pose maxAcceleration) {
        this.start = start;

        this.resolution = resolution;
        this.maxVelocity = maxVelocity;
        this.maxAcceleration = maxAcceleration;

        this.moveSpeed = moveSpeed;
        this.turnSpeed = turnSpeed;

        trajectories = new ArrayList<>();
    }

    public void add(Bezier bezier, HeadingFunction heading, double moveSpeed, TrajectoryType type) {
        trajectories.add(new Trajectory(resolution, bezier, heading, maxVelocity, maxAcceleration, type, moveSpeed));
    }

    public void add(Bezier bezier, HeadingFunction heading, TrajectoryType type) {
        trajectories.add(new Trajectory(resolution , bezier, heading, maxVelocity, maxAcceleration, type, this.moveSpeed));
    }

    public void build() {
        for (Trajectory trajectory : trajectories) {
            trajectory.build();
        }

        trajectoryIndex = 0;
        currentTrajectory = trajectories.get(0);
    }

    public boolean doneWithCurrentTrajectory(Pose position) {
        return position.withinRange(currentTrajectory.getEnd(), 0.5, 0.5, Math.toRadians(5));
    }

    public Trajectory getCurrentTrajectory() {
        return currentTrajectory;
    }

    /**
     * Follows next trajectory
     * @return true if all trajectories are complete; false if otherwise
     */
    public boolean updateTrajectory() {
        trajectoryIndex++;
        if (trajectoryIndex >= trajectories.size()) {
            return true;
        }
        currentTrajectory = trajectories.get(trajectoryIndex);
        return false;
    }
}
