#include "vex.h"
#include "auton.h"
#include "main.h"
#include <iostream>
#include <string>
using namespace vex;
using namespace std;
using namespace std::chrono;

// Drivetrain PID
void drivePID(double targetdegrees, double drivekp = 0.15, double driveki = 0.01, double drivekd = 0.7)
{
    double error = targetdegrees;
    double integral = 0;
    double lasterror = error;
    double lspeed;
    double rspeed;
    double prevdegrees;
    // double startrotation = Inertial.rotation(degrees);
    double rotdif = 0;
    double krotdif = 0;
    int stall_count = 0;
    // printf("target: %f degrees\n", targetdegrees);

    tracking.setPosition(0, degrees);
    FL.setPosition(0, degrees);
    BL.setPosition(0, degrees);
    FR.setPosition(0, degrees);
    BR.setPosition(0, degrees);
    ML.setPosition(0, degrees);
    MR.setPosition(0, degrees);

    prevdegrees = tracking.position(degrees);

    while (true)
    {
        double measureddegrees = tracking.position(degrees);
        error = targetdegrees - measureddegrees;
        if (fabs(error) < 3.0)
        {
            printf("normal exit\n");
            break;
        }
        if (fabs(measureddegrees - prevdegrees) < 5.0)
        {
            stall_count++; // add to stall_count
        }
        else
        { // if not being stalled
            stall_count = 0;
        }

        // exit when stuck for ~1000 ms
        if (stall_count > 50)
        {
            printf("stall exit\n");
            FL.stop(brake);
            FR.stop(brake);
            ML.stop(brake);
            MR.stop(brake);
            BL.stop(brake);
            BR.stop(brake);
            break;
        }

        prevdegrees = measureddegrees;

        // Integral windup
        if ((fabs(error) < fabs(targetdegrees * 0.3)) && (fabs(integral) < 150))
        {
            integral += error;
        }

        // PID calculation
        double pid = error * drivekp + integral * driveki + (error - lasterror) * drivekd;
        //printf("%.3f %.3f %.3f %.3f %.3f\n", measureddegrees, error, error * drivekp, integral * driveki, (error - lasterror) * drivekd);

        lspeed = pid;
        rspeed = pid;

        // // Heading correction
        // rotdif = Inertial.rotation(degrees) - startrotation;
        // krotdif = rotdif * 4;

        // Apply correction
        double lfinal = lspeed; //- krotdif;
        double rfinal = rspeed; //+ krotdif;

        // Convert to voltage (+-12000 mV)
        double leftVoltage = lfinal * 125;
        double rightVoltage = rfinal * 125;

        // limit :D
        if (leftVoltage > 12000)    
            leftVoltage = 12000;
        if (leftVoltage < -12000)
            leftVoltage = -12000;
        if (rightVoltage > 12000)
            rightVoltage = 12000;
        if (rightVoltage < -12000)
            rightVoltage = -12000;

        // Drive motors (direction, side of dt, voltage units)
        FL.spin(vex::forward, leftVoltage, voltageUnits::mV);
        ML.spin(vex::forward, leftVoltage, voltageUnits::mV);
        BL.spin(vex::forward, leftVoltage, voltageUnits::mV);
        FR.spin(vex::forward, rightVoltage, voltageUnits::mV);
        MR.spin(vex::forward, rightVoltage, voltageUnits::mV);
        BR.spin(vex::forward, rightVoltage, voltageUnits::mV);

        lasterror = error;
        vex::task::sleep(20);
    }
    FL.stop(brake);
    FR.stop(brake);
    ML.stop(brake);
    MR.stop(brake);
    BL.stop(brake);
    BR.stop(brake);
    double measureddegrees = tracking.position(degrees);
    error = targetdegrees - measureddegrees;
    printf("final: %f degrees, error %f\n", measureddegrees, error);
}

void pushPID(double targetdegrees, double drivekp = 0.5, double driveki = 0.25, double drivekd = 0.3)
{
    Inertial.setRotation(0, degrees);
    double error = targetdegrees;
    double integral = 0;
    double lasterror = error;
    double lspeed;
    double rspeed;
    double prevdegrees = FL.position(degrees);
    double startrotation = Inertial.rotation(degrees);
    double rotdif = 0;
    double krotdif = 0;
    double count = 0;
    // printf("target: %f degrees\n", targetdegrees);
    FL.setPosition(0, degrees);
    BL.setPosition(0, degrees);
    FR.setPosition(0, degrees);
    BR.setPosition(0, degrees);
    ML.setPosition(0, degrees);
    MR.setPosition(0, degrees);

    while (fabs(error) > 3.0)
    {
        double measureddegrees = (FL.position(degrees) + FR.position(degrees)) / 2;
        error = targetdegrees - measureddegrees;
        if (fabs(measureddegrees - prevdegrees) < 2)
        {
            count++; // add to count
        }
        else
        { // if not being stalled
            count = 0;
        }

        if (count > 3)
        { // exit when stuck for ~500 ms
            FL.stop(brake);
            FR.stop(brake);
            ML.stop(brake);
            MR.stop(brake);
            BR.stop(brake);
            BL.stop(brake);
            // printf("exit1\n");
            return;
        }

        prevdegrees = measureddegrees;

        // Integral windup
        if ((fabs(error) < fabs(targetdegrees * 0.3)) && (fabs(integral) < 150))
        {
            integral += error;
        }

        if (fabs(error) < 3.0)
        {
            FL.stop(brake);
            FR.stop(brake);
            ML.stop(brake);
            MR.stop(brake);
            BL.stop(brake);
            BR.stop(brake);
            // printf("exit2\n");
            double measureddegrees = (FL.position(degrees) + FR.position(degrees)) / 2;
            error = targetdegrees - measureddegrees;
            printf("final: %f degrees, error %f\n", measureddegrees, error);
            return;
        }

        // PID calculation
        double pid = error * drivekp + integral * driveki + (error - lasterror) * drivekd;
        // printf("FL: %f degrees, error %f %f %f %f\n", FL.position(deg), error, error * drivekp, integral * driveki, (error - lasterror) * drivekd);
        lspeed = pid;
        rspeed = pid;

        // // Heading correction
        // rotdif = Inertial.rotation(degrees) - startrotation;
        // krotdif = rotdif * 4;

        // Apply correction
        double lfinal = lspeed; //- krotdif;
        double rfinal = rspeed; //+ krotdif;

        // Set motor directions based on target sign
        directionType dir = (targetdegrees >= 0) ? vex::forward : vex::reverse;
        FL.spin(dir, fabs(lfinal), rpm);
        ML.spin(dir, fabs(lfinal), rpm);
        BL.spin(dir, fabs(lfinal), rpm);
        FR.spin(dir, fabs(rfinal), rpm);
        MR.spin(dir, fabs(rfinal), rpm);
        BR.spin(dir, fabs(rfinal), rpm);

        lasterror = error;
        vex::task::sleep(20);
    }
    // printf("whileexit\n");
    double measureddegrees = (FL.position(degrees) + FR.position(degrees)) / 2;
    error = targetdegrees - measureddegrees;
    printf("final: %f degrees, error %f\n", measureddegrees, error);
    FL.stop(brake);
    FR.stop(brake);
    ML.stop(brake);
    MR.stop(brake);
    BR.stop(brake);
    BL.stop(brake);
}

void thatonethingsheldonwants(double targetdegrees, double drivekp = 0.3, double driveki = 0.12, double drivekd = 0.5)
{
    tracking.setPosition(0, degrees);
    double error = targetdegrees;
    double integral = 0;
    double lasterror = error;
    double lspeed;
    double rspeed;
    double prevdegrees = tracking.position(degrees);
    // double startrotation = Inertial.rotation(degrees);
    double rotdif = 0;
    double krotdif = 0;
    double count = 0;
    // printf("target: %f degrees\n", targetdegrees);
    FL.setPosition(0, degrees);
    BL.setPosition(0, degrees);
    FR.setPosition(0, degrees);
    BR.setPosition(0, degrees);
    ML.setPosition(0, degrees);
    MR.setPosition(0, degrees);

    while (fabs(error) > 3.0)
    {
        double measureddegrees = tracking.position(degrees);
        error = targetdegrees - measureddegrees;
        if (fabs(measureddegrees - prevdegrees) < 2)
        {
            count++; // add to count
        }
        else
        { // if not being stalled
            count = 0;
        }

        if (count > 40)
        { // exit when stuck for ~500 ms
            FL.stop(brake);
            FR.stop(brake);
            ML.stop(brake);
            MR.stop(brake);
            BR.stop(brake);
            BL.stop(brake);
            // printf("exit1\n");
            return;
        }

        prevdegrees = measureddegrees;

        // Integral windup
        if ((fabs(error) < fabs(targetdegrees * 0.3)) && (fabs(integral) < 150))
        {
            integral += error;
        }

        if (fabs(error) < 3.0)
        {
            FL.stop(brake);
            FR.stop(brake);
            ML.stop(brake);
            MR.stop(brake);
            BL.stop(brake);
            BR.stop(brake);
            // printf("exit2\n");
            double measureddegrees = tracking.position(degrees);
            error = targetdegrees - measureddegrees;
            // printf("final: %f degrees, error %f\n", measureddegrees, error);
            return;
        }

        // PID calculation
        double pid = (error * drivekp + integral * driveki + (error - lasterror) * drivekd) * 0.4;
        // printf("t: %f degrees, error %f %f %f %f\n", tracking.position(deg), error, error * drivekp, integral * driveki, (error - lasterror) * drivekd);

        if (pid > 300)
        {
            pid = 300;
        }

        lspeed = pid;
        rspeed = pid;

        // // Heading correction
        // rotdif = Inertial.rotation(degrees) - startrotation;
        // krotdif = rotdif * 4;

        // Apply correction
        double lfinal = lspeed; //- krotdif;
        double rfinal = rspeed; //+ krotdif;

        // Set motor directions based on target sign
        directionType dir = (lfinal >= 0) ? vex::forward : vex::reverse;
        FL.spin(dir, fabs(lfinal), rpm);
        ML.spin(dir, fabs(lfinal), rpm);
        BL.spin(dir, fabs(lfinal), rpm);
        FR.spin(dir, fabs(rfinal), rpm);
        MR.spin(dir, fabs(rfinal), rpm);
        BR.spin(dir, fabs(rfinal), rpm);

        lasterror = error;
        vex::task::sleep(10);
    }
    // printf("whileexit\n");
    double measureddegrees = tracking.position(degrees);
    error = targetdegrees - measureddegrees;
    // printf("final: %f degrees, error %f\n", measureddegrees, error);
    FL.stop(brake);
    FR.stop(brake);
    ML.stop(brake);
    MR.stop(brake);
    BR.stop(brake);
    BL.stop(brake);
}

void slowdrivePID(double targetdegrees, double drivekp = 0.3, double driveki = 0.12, double drivekd = 0.5)
{
    tracking.setPosition(0, degrees);
    double error = targetdegrees;
    double integral = 0;
    double lasterror = error;
    double lspeed;
    double rspeed;
    double prevdegrees = tracking.position(degrees);
    // double startrotation = Inertial.rotation(degrees);
    double rotdif = 0;
    double krotdif = 0;
    double count = 0;
    // printf("target: %f degrees\n", targetdegrees);
    FL.setPosition(0, degrees);
    BL.setPosition(0, degrees);
    FR.setPosition(0, degrees);
    BR.setPosition(0, degrees);
    ML.setPosition(0, degrees);
    MR.setPosition(0, degrees);

    while (fabs(error) > 3.0)
    {
        double measureddegrees = tracking.position(degrees);
        error = targetdegrees - measureddegrees;
        if (fabs(measureddegrees - prevdegrees) < 2)
        {
            count++; // add to count
        }
        else
        { // if not being stalled
            count = 0;
        }

        if (count > 40)
        { // exit when stuck for ~500 ms
            FL.stop(brake);
            FR.stop(brake);
            ML.stop(brake);
            MR.stop(brake);
            BR.stop(brake);
            BL.stop(brake);
            // printf("exit1\n");
            return;
        }

        prevdegrees = measureddegrees;

        // Integral windup
        if ((fabs(error) < fabs(targetdegrees * 0.3)) && (fabs(integral) < 150))
        {
            integral += error;
        }

        if (fabs(error) < 3.0)
        {
            FL.stop(brake);
            FR.stop(brake);
            ML.stop(brake);
            MR.stop(brake);
            BL.stop(brake);
            BR.stop(brake);
            // printf("exit2\n");
            double measureddegrees = tracking.position(degrees);
            error = targetdegrees - measureddegrees;
            // printf("final: %f degrees, error %f\n", measureddegrees, error);
            return;
        }

        // PID calculation
        double pid = (error * drivekp + integral * driveki + (error - lasterror) * drivekd) * 0.75;
        // printf("t: %f degrees, error %f %f %f %f\n", tracking.position(deg), error, error * drivekp, integral * driveki, (error - lasterror) * drivekd);

        if (pid > 300)
        {
            pid = 300;
        }

        lspeed = pid;
        rspeed = pid;

        // // Heading correction
        // rotdif = Inertial.rotation(degrees) - startrotation;
        // krotdif = rotdif * 4;

        // Apply correction
        double lfinal = lspeed; //- krotdif;
        double rfinal = rspeed; //+ krotdif;

        // Set motor directions based on target sign
        directionType dir = (lfinal >= 0) ? vex::forward : vex::reverse;
        FL.spin(dir, fabs(lfinal), rpm);
        ML.spin(dir, fabs(lfinal), rpm);
        BL.spin(dir, fabs(lfinal), rpm);
        FR.spin(dir, fabs(rfinal), rpm);
        MR.spin(dir, fabs(rfinal), rpm);
        BR.spin(dir, fabs(rfinal), rpm);

        lasterror = error;
        vex::task::sleep(10);
    }
    // printf("whileexit\n");
    double measureddegrees = tracking.position(degrees);
    error = targetdegrees - measureddegrees;
    // printf("final: %f degrees, error %f\n", measureddegrees, error);
    FL.stop(brake);
    FR.stop(brake);
    ML.stop(brake);
    MR.stop(brake);
    BR.stop(brake);
    BL.stop(brake);
}

void turnPID(double turndegrees, double turnkp = 1.5, double turnki = 0.04, double turnkd = 2.3)
{
    Inertial.setRotation(0, degrees);
    double error = turndegrees;
    double integral = 0;
    double lasterror = error;
    double speed = 0;
    // printf("target: %f degrees\n", turndegrees);
    double currentdeg = Inertial.rotation(degrees);
    double prevdeg = currentdeg;
    int stall_count = 0;
    double lspeed;
    double rspeed;

    while (true)
    {
        currentdeg = Inertial.rotation(degrees);
        //double actualTurned = currentdeg - prevdeg;
        error = turndegrees - currentdeg; //actualTurned;

        if (fabs(error) < 1.5)
        {
            printf("normal exit\n");
            break;
        }

        // printf("deg: %f degrees, error %f %f %f %f, speed %f\n", currentdeg, error, error * turnkp, integral * turnki, (error - lasterror) * turnkd, speed);
        if (fabs(currentdeg - prevdeg) < 0.4)
        {
            stall_count++;
        }
        else
        {
            stall_count = 0;
        }

        // exit when stuck for ~500 ms
        if (stall_count > 30)
        {
            printf("stall exit\n");
            break;
        }

        // Integral windup
        if ((fabs(error) < fabs(turndegrees * 0.3)) && (fabs(integral) < 150))
        {
            integral += error;
        }

        // PID calculation
        double pid = error * turnkp + integral * turnki + (error - lasterror) * turnkd;
        //printf("%.3f %.3f %.3f %.3f %.3f\n", currentdeg, error, error * turnkp, integral * turnki, (error - lasterror) * turnkd);

        // Convert to voltage (+-12000 mV)
        double leftVoltage = pid * 120;
        double rightVoltage = -(pid * 120);

        // limit :D
        if (leftVoltage > 12000)
            leftVoltage = 12000;
        if (leftVoltage < -12000)
            leftVoltage = -12000;
        if (rightVoltage > 12000)
            rightVoltage = 12000;
        if (rightVoltage < -12000)
            rightVoltage = -12000;
        if (rightVoltage > 0 && rightVoltage < 700)
            rightVoltage = 700;
        if (rightVoltage < 0 && rightVoltage > -700)
            rightVoltage = -700;
        if (leftVoltage > 0 && leftVoltage < 700)
            leftVoltage = 700;
        if (leftVoltage < 0 && leftVoltage > -700)
            leftVoltage = -700;

        // Drive motors
        FL.spin(vex::forward, leftVoltage, voltageUnits::mV);
        ML.spin(vex::forward, leftVoltage, voltageUnits::mV);
        BL.spin(vex::forward, leftVoltage, voltageUnits::mV);
        FR.spin(vex::forward, rightVoltage, voltageUnits::mV);
        MR.spin(vex::forward, rightVoltage, voltageUnits::mV);
        BR.spin(vex::forward, rightVoltage, voltageUnits::mV);

        lasterror = error;
        prevdeg = currentdeg;
        vex::task::sleep(20);
    }
    FL.stop(brake);
    ML.stop(brake);
    BL.stop(brake);
    FR.stop(brake);
    MR.stop(brake);
    BR.stop(brake);
    currentdeg = Inertial.rotation(degrees);
    printf("deg %f\n", currentdeg);
}

void turnpushPID(double turndegrees, double turnkp = 2.6, double turnki = 0.035, double turnkd = 3.3) {
    Inertial.setRotation(0, degrees);  // reset to 0
    double error = turndegrees;
    double integral = 0;
    double lasterror = error;
    double speed = 0;
    //printf("target: %f degrees\n", turndegrees);
    double currentdeg = Inertial.rotation(degrees);
    double prevdeg = currentdeg;
    double count = 0;

    while (fabs(error) > 2) {
        currentdeg = Inertial.rotation(degrees);
        double actualTurned = currentdeg - prevdeg;
        error = turndegrees - actualTurned;

        if(fabs(error) < 2) {
            FL.stop(brake);
            FR.stop(brake);
            ML.stop(brake);
            MR.stop(brake);
            BL.stop(brake);
            BR.stop(brake);
            currentdeg = Inertial.rotation(degrees);
            printf("deg %f\n", currentdeg);
            break;
        }

        //printf("deg: %f degrees, error %f %f %f %f, speed %f\n", currentdeg, error, error * turnkp, integral * turnki, (error - lasterror) * turnkd, speed);
        if (fabs(currentdeg - prevdeg) < 0.3) {
            count++;
        } else {
            count = 0;
        }

        if (count > 10) { //exit after 400 msec
            //printf("stuck\n");
            break;
        }

     //Integral windup
       if ((fabs(error) < fabs(turndegrees * 0.9)) && (fabs(integral) < 1000)) {
           integral += error;
       }

        speed = error * turnkp + integral * turnki + (error - lasterror) * turnkd;
        //printf("deg: %f degrees, error %f %f %f %f %f\n", currentdeg, error, error * turnkp, integral * turnki, (error - lasterror) * turnkd, speed);

        if (speed > 600) speed = 600;
        if (speed < -600) speed = -600;

        FL.spin(fwd, speed, rpm);
        ML.spin(fwd, speed, rpm);
        BL.spin(fwd, speed, rpm);
        FR.spin(fwd, -speed, rpm);
        MR.spin(fwd, -speed, rpm);
        BR.spin(fwd, -speed, rpm);

        lasterror = error;
        vex::task::sleep(20);
    }
    //printf("whileexit\n");
    FL.stop(brake);
    ML.stop(brake);
    BL.stop(brake);
    FR.stop(brake);
    MR.stop(brake);
    BR.stop(brake);
    vex::task::sleep(200);
    currentdeg = Inertial.rotation(degrees);
    printf("final %f\n", currentdeg);
}
// AH. ah. ahhh~~~
// inchestodegrees code for drivePID
double inchestodegrees(double inches)
{
    return ((inches / (2.75 * M_PI)) * 360.0);
}

// random auton intake controls
void intaking()
{
    intake.spin(vex::forward, 11000, voltageUnits::mV);
    outake.spin(vex::reverse, 1500, voltageUnits::mV);
}

void outtake()
{
    intake.spin(vex::reverse, 8000, voltageUnits::mV);
    outake.spin(vex::reverse, 8000, voltageUnits::mV);
}

void directscoring()
{
    intake.spin(vex::forward, 11000, voltageUnits::mV);
    outake.spin(vex::forward, 11000, voltageUnits::mV);
}

void middlegoal()
{
    outake.spin(vex::forward, 8500, voltageUnits::mV);
}

void intakeStop()
{
    intake.stop(brake);
    outake.stop(brake);
}

void hardstop()
{
    FL.stop(brake);
    FR.stop(brake);
    ML.stop(brake);
    MR.stop(brake);
    BR.stop(brake);
    BL.stop(brake);
}

void tsfpmo()
{
    FL.spin(vex::reverse, 9000, voltageUnits::mV);
    ML.spin(vex::reverse, 9000, voltageUnits::mV);
    BL.spin(vex::reverse, 9000, voltageUnits::mV);
    FR.spin(vex::reverse, 9000, voltageUnits::mV);
    MR.spin(vex::reverse, 9000, voltageUnits::mV);
    BR.spin(vex::reverse, 9000, voltageUnits::mV);
    vex::task::sleep(500);
    hardstop();
}

void sheldonisapoo()
{
    intake.spin(vex::forward, 10000, voltageUnits::mV);
    outake.spin(vex::reverse, 1000, voltageUnits::mV);
    vex::task::sleep(1100);
    intake.stop(brake);
    outake.stop(brake);
}

void sheldonisaskillspoo()
{
    FL.spin(vex::forward, 6000, voltageUnits::mV);
    ML.spin(vex::forward, 6000, voltageUnits::mV);
    BL.spin(vex::forward, 6000, voltageUnits::mV);
    FR.spin(vex::forward, 6000, voltageUnits::mV);
    MR.spin(vex::forward, 6000, voltageUnits::mV);
    BR.spin(vex::forward, 6000, voltageUnits::mV);
    vex::task::sleep(1300);
    hardstop();
}

void sheldonisverytall()
{
    FL.spin(vex::forward, 7000, voltageUnits::mV);
    ML.spin(vex::forward, 7000, voltageUnits::mV);
    BL.spin(vex::forward, 7000, voltageUnits::mV);
    FR.spin(vex::forward, 7000, voltageUnits::mV);
    MR.spin(vex::forward, 7000, voltageUnits::mV);
    BR.spin(vex::forward, 7000, voltageUnits::mV);
    vex::task::sleep(500);
    hardstop();
}

void fakeantijam()
{
    outtake();
    vex::task::sleep(300);
    directscoring();
}

void PUSHYAYAY()
{
    pushPID(inchestodegrees(10.0));
    turnpushPID(-45);
    pushPID(inchestodegrees(-13.5));
    turnpushPID(45);
    pushPID(inchestodegrees(-19.0));
}

void auton1()
{
    intaking();
    slowdrivePID(inchestodegrees(28.0));
    turnPID(85.0);
    drivePID(inchestodegrees(29.0));
    intakeStop();
    turnPID(54.0);
    mlm.set(true);
    vex::task::sleep(500);
    intaking();
    drivePID(inchestodegrees(19.5));
    vex::task::sleep(100);
    intakeStop();
    drivePID(inchestodegrees(-29.5));
    directscoring();
    vex::task::sleep(1700);
    intakeStop();
    PUSHYAYAY();
}

void auton2()
{
    intaking();
    slowdrivePID(inchestodegrees(26.0));
    turnPID(-85.0);
    drivePID(inchestodegrees(29.5));
    intakeStop();
    turnPID(-55.0);
    mlm.set(true);
    vex::task::sleep(500);
    intaking();
    slowdrivePID(inchestodegrees(19.0));
    vex::task::sleep(300);
    drivePID(inchestodegrees(-29.0));
    directscoring();
    mlm.set(false);
    vex::task::sleep(1700);
    intakeStop();
    PUSHYAYAY();
}

void auton3()
{
    intake.spin(vex::forward, 11000, voltageUnits::mV);
    thatonethingsheldonwants(inchestodegrees(30.0));
    turnPID(-115.0);
    drivePID(inchestodegrees(-10.0));
    outake.spin(vex::forward, 11000, voltageUnits::mV);
    vex::task::sleep(400);
    outake.stop(brake);
    intake.stop(brake);
    turnPID(10);
    thatonethingsheldonwants(inchestodegrees(40.25));
    mlm.set(true);
    intaking();
    turnPID(-57.0);
    drivePID(inchestodegrees(18.5));
    hardstop();
    vex::task::sleep(100);
    slowdrivePID(inchestodegrees(-29.0));
    directscoring();
}

void auton4()
{
    intaking();
    thatonethingsheldonwants(inchestodegrees(26));
    turnPID(-105);
    drivePID(inchestodegrees(29.0));
    intakeStop();
    turnPID(-57.0);
    slowdrivePID(inchestodegrees(-17));
    directscoring();
    vex::task::sleep(1500);
    intakeStop();
    drivePID(inchestodegrees(15));
    turnPID(-45);
    drivePID(inchestodegrees(-13));
    turnPID(45);
    thatonethingsheldonwants(inchestodegrees(-24));
}

void auton5()
{
    intaking();
    thatonethingsheldonwants(inchestodegrees(28));
    turnPID(105);
    drivePID(inchestodegrees(28.5));
    intakeStop();
    turnPID(55.0);
    drivePID(inchestodegrees(-16));
    directscoring();
    vex::task::sleep(1500);
    intakeStop();
    drivePID(inchestodegrees(12));
    turnPID(-45);
    drivePID(inchestodegrees(-13));
    turnPID(45);
    thatonethingsheldonwants(inchestodegrees(-21));
}


void auton6()
{
    drivePID(inchestodegrees(19.5));
    //turnPID(54);
}

// void auton3(){
//     //go to first loader
//     skillsdrivePID(inchestodegrees(31.5)); //31.5
//     turnPID(88.5);
//     mlm.set(true);
//     wait(500, msec);

//     //get blocks
//     intaking();
//     drivePID(inchestodegrees(8.67));
//     wait(500, msec);
//     sheldonisverytall();
//     wait(2000, msec);
//     intakeStop();

//     //score on first goal
//     thatonethingsheldonwants(inchestodegrees(-30));
//     directscoring();
//     mlm.set(false);
//     wait(2000, msec);
//     fakeantijam();
//     wait(1000, msec);
//     intakeStop();

//     //travel to other loader
//     drivePID(inchestodegrees(13));
//     turnPID(88); //90 or 89
//     wait(500, msec);
//     skillsdrivePID(inchestodegrees(99.0));
//     wait(500, msec);
//     turnPID(-89);

//     //align to goal
//     slowdrivePID(inchestodegrees(-18));
//     directscoring();
//     wait(2000, msec);
//     intakeStop();

//     //get blocks
//     mlm.set(true);
//     intaking();
//     skillsdrivePID(inchestodegrees(34));
//     wait(1500, msec);
//     sheldonisverytall();
//     wait(2500, msec);
//     intakeStop();
//     turnPID(4.67);

//     //score on second goal
//     skillsdrivePID(inchestodegrees(-32));
//     drivePID(inchestodegrees(-7));
//     directscoring();
//     mlm.set(false);
//     wait(2000, msec);
//     fakeantijam();
//     wait(3000, msec);
//     intakeStop();

//     //park.
//     drivePID(inchestodegrees(14));
//     turnPID(-60);
//     drivePID(inchestodegrees(33.0));
//     turnPID(-26);
//     outtake();
//     skillsdrivePID(inchestodegrees(38.6));
//     //sheldonisaskillspoo();
//     }