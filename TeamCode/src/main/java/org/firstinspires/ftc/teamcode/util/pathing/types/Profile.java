package org.firstinspires.ftc.teamcode.util.pathing.types;

import org.firstinspires.ftc.teamcode.util.types.Pose;

public class Profile {
    public Pose velocity, acceleration;

    public Profile() {
        velocity = new Pose();
        acceleration = new Pose();
    }

    public Profile(Pose velocity, Pose acceleration) {
        this.velocity = velocity;
        this.acceleration = acceleration;
    }
}

