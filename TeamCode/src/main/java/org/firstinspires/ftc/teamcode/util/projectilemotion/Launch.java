package org.firstinspires.ftc.teamcode.util.projectilemotion;


import org.firstinspires.ftc.teamcode.subsystems.OdometrySubsystem;


public class Launch {
    double targetX, targetY, targetZ;
    double currentX, currentY, currentZ;
    double dX = targetX - currentX;
    double dY = targetY - currentY;
    double dZ = targetZ - currentZ;
    double launchAngleDegrees;
    double launchAngleRadians = Math.toRadians(launchAngleDegrees);
    double gravity = 9.81;
    double headingAngle = Math.atan2(targetY, targetX);


    OdometrySubsystem odo;
    double vrx,vry;
    double percentError = 100;
    double percentErrorNow;


    double velocitySolved;


    public void init(OdometrySubsystem odo) {
        this.odo = odo;
    }


    public double solveVelocity(double targetX, double targetY, double targetZ) {
        vrx = odo.getVelocity().x;
        vry = odo.getVelocity().y;
        currentX = odo.getPosition().x;
        currentY = odo.getPosition().y;
        double dX = targetX - currentX;
        double dY = targetY - currentY;
        double dZ = targetZ - currentZ;


        double guessValue = 0;


        for (int i = 0; i < 1800; i++) {
            double sin = Math.sin(launchAngleRadians);
            double cos = Math.cos(launchAngleRadians);
            guessValue +=0.01;


            double t = (-guessValue * sin + Math.sqrt(guessValue * guessValue * sin * sin + 2 * gravity * dZ)) / gravity;
            double guessValue2 = Math.sqrt((Math.pow((dX / t) - vrx, 2) + Math.pow((dY / t) - vry, 2)) / Math.pow(cos, 2));
            percentErrorNow = Math.abs(guessValue2 - guessValue);
            if (percentErrorNow < percentError) {
                velocitySolved = guessValue;
                percentError = percentErrorNow;




            }


        }
        return  velocitySolved;




    }






}



