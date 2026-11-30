package org.firstinspires.ftc.teamcode.robot.core.control.controllers;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.robot.core.math.linalg.Vector;

public class ShootingWhileMoving {
    SWMParameters params;
    Vector a = Vector.zero(3), b = Vector.zero(3);

    public ShootingWhileMoving(SWMParameters parameters) { params = parameters; }

    public Pose apply(Pose robot, Vector turretOffset, Velocity velocity, double toF) {
        // turret pose application depends on robot heading
        a.set(robot.x(), robot.y(), 0.0);
        Vector.add(a, turretOffset, b);

        // apply swm
        return new Pose(
                b.at(0) - (params.linearLatency + toF) * velocity.vx,
                b.at(1) - (params.linearLatency + toF) * velocity.vy,
                robot.heading() - params.rotationalLatency * velocity.omega
        );
    }

    public static class SWMParameters {
        public double linearLatency, rotationalLatency;

        public SWMParameters(double linearLatency, double rotationalLatency) { this.linearLatency = linearLatency; this.rotationalLatency = rotationalLatency; }
    }
}
