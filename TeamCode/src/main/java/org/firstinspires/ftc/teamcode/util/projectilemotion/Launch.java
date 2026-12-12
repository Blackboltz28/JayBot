package org.firstinspires.ftc.teamcode.util.projectilemotion;


import static java.lang.Math.cos;
import static java.lang.Math.sin;

import org.firstinspires.ftc.teamcode.subsystems.OdometrySubsystem;
import org.firstinspires.ftc.teamcode.util.types.Pair;


public class Launch {
    double targetX, targetY, targetZ;
    double currentX, currentY, currentZ;
    double dX = targetX - currentX;
    double dY = targetY - currentY;
    double dZ = targetZ - currentZ;
    double launchAngleDegrees;
    double launchAngleRadians = Math.toRadians(launchAngleDegrees);
    double g = 386.08858;  // inches???
    double headingAngle = Math.atan2(targetY, targetX);


    OdometrySubsystem odo;
    double vrx,vry;

    double velocitySolved;


    public void init(OdometrySubsystem odo) {
        this.odo = odo;
    }

    double velocityFor(double t) {
        return Math.sqrt((Math.pow((dX / t) - vrx, 2) + Math.pow((dY / t) - vry, 2))/ (cos(launchAngleRadians)*cos(launchAngleRadians)));
    }
    double timeFor(double v) {
        return (v*sin(launchAngleRadians)+Math.sqrt(v*v*sin(launchAngleRadians)*sin(launchAngleRadians)-2*g*dZ))/g;
    }


    public Pair solveVelocity(double targetX, double targetY, double targetZ) {
        vrx = odo.getVelocity().x;
        vry = odo.getVelocity().y;
        currentX = odo.getPosition().x;
        currentY = odo.getPosition().y;
        double dx = targetX - currentX;
        double dy = targetY - currentY;
        double dz = targetZ - currentZ;
        double LR = 0.5;
        double t = 0.67;
        double v = velocityFor(t);
        for (int i = 0; i < 200; i++) {
            double tTarget = timeFor(v);
            double newT = t + LR * (tTarget - t);
            boolean done = Math.abs(newT - t) < 1e-6;
            t = newT;
            v = velocityFor(t);
            if (done) break;
        }


        return new Pair(v,t);




    }
    public  double solveHeading(double targetX, double targetY, double targetZ){
        vrx = odo.getVelocity().x;
        vry = odo.getVelocity().y;
        currentX = odo.getPosition().x;
        currentY = odo.getPosition().y;
        double dx = targetX - currentX;
        double dy = targetY - currentY;
        Pair solve = solveVelocity(targetX,targetY,targetZ);
        double t = (double) solve.getSecond();
        double heading = Math.atan2(dy / t - vry, dx / t - vrx);
        return heading;
    }






}



