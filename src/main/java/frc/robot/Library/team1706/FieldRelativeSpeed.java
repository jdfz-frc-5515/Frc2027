package frc.robot.Library.team1706;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public class FieldRelativeSpeed {
    public double vx;
    public double vy;
    public double omega;

    public FieldRelativeSpeed(double vx, double vy, double omega) {
        this.vx = vx;
        this.vy = vy;
        this.omega = omega;
    }

    public void setX(double x) {
        this.vx=x;
    }
    
    public void setY(double y) {
        this.vy=y;
    }

    public double getX() {
        return this.vx;
    }
    public double getY() {
        return this.vy;
    }
    public double getOmega() {
        return this.omega;
    }

    public void setOmega(double omega) {
        this.omega = omega;
    }

    public FieldRelativeSpeed(ChassisVelocities chassisSpeed, Rotation2d gyro) {
        this(chassisSpeed.vx * gyro.getCos() - chassisSpeed.vy * gyro.getSin(),
                chassisSpeed.vy * gyro.getCos() + chassisSpeed.vx * gyro.getSin(),
                chassisSpeed.omega);
    }

    public FieldRelativeSpeed() {
        this.vx = 0.0;
        this.vy = 0.0;
        this.omega = 0.0;
    }

}
