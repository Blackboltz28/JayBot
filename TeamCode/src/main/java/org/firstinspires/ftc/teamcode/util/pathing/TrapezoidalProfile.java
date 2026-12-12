package org.firstinspires.ftc.teamcode.util.pathing;


import org.firstinspires.ftc.teamcode.util.pathing.types.Profile;
import org.firstinspires.ftc.teamcode.util.pathing.types.TrajectoryType;
import org.firstinspires.ftc.teamcode.util.types.Pose;

public class TrapezoidalProfile {
    private final double maxTransVel, maxTransAccel;
    private Profile[] profiles;

    private final double t_step;

    public TrapezoidalProfile(double resolution, Pose maxVelocity, Pose maxAcceleration) {

        this.t_step = resolution;

        // For maxVelocity & maxAcceleration - x: move, y: strafe, heading: turn
        maxTransVel = Math.min(maxVelocity.x, maxVelocity.y);
        maxTransAccel = Math.min(maxAcceleration.x, maxAcceleration.y);
    }

    public Profile get(double t) {
        return profiles[(int) Math.round(t * t_step)];
    }

    public Profile calculate(Trajectory trajectory, double t, double moveSpeed) {
        Profile profile = new Profile();

        double maxVel = maxTransVel * moveSpeed;

        double totalDistance = trajectory.getBezier().getLength();

        double startDirection = trajectory.getBezier().calculateDirection(0);

        double endVelocity = 0.0;
        if (trajectory.getType() == TrajectoryType.STOP || trajectory.getType() == TrajectoryType.TIMED) {
            endVelocity = 0.0;
        } else if (trajectory.getType() == TrajectoryType.THROUGH) {
            endVelocity = maxVel;
        }

        // Projected starting velocity (how much of the start velocity is going in the direction the robot needs to go)
        double start_vel_projected = trajectory.getStartVelocity().magnitude() * Math.cos(startDirection - trajectory.getStartVelocity().toPoint().direction());

        double delta_v_up = maxVel - start_vel_projected;
        double delta_x_up = (delta_v_up * delta_v_up) / (2 * maxTransAccel);

        double delta_v_down = endVelocity - maxVel;
        double delta_x_down = (delta_v_down * delta_v_down) / (2 * maxTransAccel);

        double delta_x_top = totalDistance - delta_x_up - delta_x_down;

        double distance = trajectory.getBezier().getDistance(t);

        double transVel, transAccel;

        if (distance <= delta_x_up) {
            transVel = (distance / delta_x_up) * (delta_v_up) + start_vel_projected;
            transAccel = maxTransAccel;
        } else if (distance <= delta_x_top) {
            transVel = maxVel;
            transAccel = 0.0;
        } else {
            transVel = ((distance - delta_x_up - delta_x_top) / delta_x_down) * (delta_v_down) + endVelocity;
            transAccel = -maxTransAccel;
        }

        double direction = trajectory.getBezier().calculateDirection(t);

        profile.velocity.x = transVel * Math.cos(direction);
        profile.velocity.y = transVel * Math.sin(direction);
        profile.acceleration.x = transAccel * Math.sin(direction);
        profile.acceleration.y = transAccel * Math.cos(direction);

        return profile;
    }

    public Pose getEndVelocity() {
        return profiles[(int) ((1.0 - t_step) / t_step)].velocity;
    }

    public void build(Trajectory trajectory, double moveSpeed) {
        profiles = new Profile[(int) (1.0 / t_step + 1)];

        for (double t = 0.0; t < 1.0; t += t_step) {
            profiles[(int) (t / t_step)] = calculate(trajectory, t, moveSpeed);
        }
    }
}

