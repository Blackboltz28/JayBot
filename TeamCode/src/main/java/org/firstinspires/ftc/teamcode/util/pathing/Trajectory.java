package org.firstinspires.ftc.teamcode.util.pathing;

import org.firstinspires.ftc.teamcode.util.pathing.types.Bezier;
import org.firstinspires.ftc.teamcode.util.pathing.types.Profile;
import org.firstinspires.ftc.teamcode.util.pathing.types.TrajectoryType;
import org.firstinspires.ftc.teamcode.util.types.Pose;

public class Trajectory {
    private final Bezier bezier;
    private final HeadingFunction heading;
    private final TrapezoidalProfile profile;
    private final TrajectoryType type;
    private final Pose startVelocity;
    private Pose endVelocity;
    private double moveSpeed = 0.0;
    private double distance;
    private Pose target;

    public Trajectory(double resolution, Bezier bezier, HeadingFunction heading, Pose maxVelocity, Pose maxAcceleration, TrajectoryType type, double moveSpeed) {
        this.bezier = bezier;
        this.heading = heading;
        this.profile = new TrapezoidalProfile(resolution, maxVelocity, maxAcceleration);

        this.moveSpeed = moveSpeed;

        this.type = type;

        this.startVelocity = new Pose();

        this.distance = 0.0;
    }

    public Trajectory(double resolution, Pose startVelocity, Bezier bezier, HeadingFunction heading, Pose maxVelocity, Pose maxAcceleration, TrajectoryType type, double moveSpeed) {
        this.bezier = bezier;
        this.heading = heading;
        this.profile = new TrapezoidalProfile(resolution, maxVelocity, maxAcceleration);

        this.moveSpeed = moveSpeed;

        this.type = type;

        this.startVelocity = startVelocity;

        this.distance = 0.0;
    }

    /**
     * No Béziers, only a single pose target
     * @param target target pose
     */
    public Trajectory(Pose target, TrajectoryType type) {
        this.target = target;
        this.type = type;

        this.startVelocity = null;
        this.bezier = null;
        this.heading = null;
        this.profile = null;
    }

    public void build() {
        if (bezier != null) {
            bezier.build();
        }

        if (profile != null) {
            profile.build(this, moveSpeed);
            endVelocity = profile.getEndVelocity();
        }
    }

    public void updateDistance(Pose position) {
        if (bezier != null) {
            distance = bezier.getDistance(position.toPoint());
        } else {
            distance = 0.0;
        }
    }
    public Profile getProfile() {
        if (bezier != null && profile != null) {
            return profile.get(bezier.dist_to_t(distance));
        }
        return new Profile();
    }
    public Pose getTargetPose() {
        if (bezier != null && heading != null) {
            double t = bezier.dist_to_t(distance);
            return new Pose(bezier.get(t), heading.get(t));
        } else {
            return target;
        }
    }
    public double getTargetHeading() {
        if (bezier != null && heading != null) {
            return heading.get(bezier.dist_to_t(distance));
        }
        return 0.0;
    }
    public void setMoveSpeed(double moveSpeed) {
        this.moveSpeed = moveSpeed;
    }
    public HeadingFunction getHeadingFunction() {
        return heading;
    }
    public Pose getEnd() {
        if (bezier != null && heading != null) {
            return new Pose(bezier.calculatePoint(1.0), heading.get(1.0));
        }
        return target;
    }
    public Pose getStartVelocity() {
        return startVelocity;
    }
    public Pose getEndVelocity() {
        return endVelocity;
    }
    public TrajectoryType getType() {
        return type;
    }
    public Bezier getBezier() {
        return bezier;
    }
    public double getDistance() {
        return distance;
    }
}
