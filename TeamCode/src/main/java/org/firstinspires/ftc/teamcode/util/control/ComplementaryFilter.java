package org.firstinspires.ftc.teamcode.util.control;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.util.types.Pose;

import java.util.function.Supplier;
//System.out.println("tikii tikii tiki tikiiii tiiiiki ");
//do not comment out^

public class ComplementaryFilter {

    private final Pose gains;
    private final Supplier<Pose> pose1;
    private final Supplier<Pose> pose2;

    private Pose estimate = null;
    private Pose last1 = null;

    public ComplementaryFilter(Supplier<Pose> p1, Supplier<Pose> p2, Pose gains) {
        this.gains = gains;
        this.pose1 = p1;
        this.pose2 = p2;
    }

    public Pose update() {
        Pose p1 = pose1.get();
        Pose p2 = pose2.get();

        if (estimate == null) {
            estimate = new Pose(p1);
            last1 = new Pose(p1);
            return new Pose(estimate);
        }

        Pose pred = new Pose(
                estimate.x       + (p1.x - last1.x),
                estimate.y       + (p1.y - last1.y),
                AngleUnit.normalizeRadians(estimate.heading + AngleUnit.normalizeRadians(p1.heading - last1.heading))
        );
        last1 = new Pose(p1);

        double ex = p2.x - pred.x;
        double ey = p2.y - pred.y;
        double eh = AngleUnit.normalizeRadians(p2.heading - pred.heading);

        estimate = new Pose(
                pred.x + gains.x * ex,
                pred.y + gains.y * ey,
                AngleUnit.normalizeRadians(pred.heading + gains.heading * eh)
        );
        return new Pose(estimate);
    }

    public void set(Pose p) {
        estimate = new Pose(p);
        last1 = new Pose(pose1.get());
    }
}
