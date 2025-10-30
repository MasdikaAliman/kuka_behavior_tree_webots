#ifndef BASE_CONTROLLER_HPP
#define BASE_CONTROLLER_HPP

#include <vector>
#include <webots/Motor.hpp>

#define SPEED 4.0
#define MAX_SPEED 0.3
#define SPEED_INCREMENT 0.05
#define DISTANCE_TOLERANCE 0.001
#define ANGLE_TOLERANCE 0.001

// robot geometry
#define WHEEL_RADIUS 0.05
#define LX 0.228 // longitudinal distance from robot's COM to wheel [m].
#define LY 0.158 // lateral distance from robot's COM to wheel [m].

class BaseController
{
private:
    std::vector<webots::Motor *> motor_;
    double robot_vx, robot_vy, robot_vtheta;

public:
    BaseController(){
        robot_vx = 0.0;
        robot_vy = 0.0;
        robot_vtheta = 0.0;
    }

    ~BaseController(){}

    void init_motor(webots::Motor *fl, webots::Motor *fr, webots::Motor *rl, webots::Motor *rr){
        motor_.reserve(4);  
        motor_.push_back(fl);
        motor_.push_back(fr);
        motor_.push_back(rl);
        motor_.push_back(rr);
    }    



    void base_set_wheel_velocity(webots::Motor *t, double velocity)
    {
        t->setPosition(INFINITY);
        t->setVelocity(velocity);
    }

    void base_set_wheel_speeds(const double speeds[4]){
        for (int i = 0; i < 4; i++)
            base_set_wheel_velocity(motor_[i], speeds[i]);
    }

    void base_move(double vx, double vy, double omega)
    {
        double speeds[4];
        speeds[0] = 1 / WHEEL_RADIUS * (vx + vy + (LX + LY) * omega);
        speeds[1] = 1 / WHEEL_RADIUS * (vx - vy - (LX + LY) * omega);
        speeds[2] = 1 / WHEEL_RADIUS * (vx - vy + (LX + LY) * omega);
        speeds[3] = 1 / WHEEL_RADIUS * (vx + vy - (LX + LY) * omega);
        base_set_wheel_speeds(speeds);
        printf("Speeds: vx=%.2f[m/s] vy=%.2f[m/s] ω=%.2f[rad/s]\n", vx, vy, omega);
    }

    void base_reset()
    {
        static double speeds[4] = {0.0, 0.0, 0.0, 0.0};
        base_set_wheel_speeds(speeds);
        robot_vx = 0.0;
        robot_vy = 0.0;
        robot_vtheta = 0.0;
    }

    void base_forwards()
    {
        static double speeds[4] = {SPEED, SPEED, SPEED, SPEED};
        base_set_wheel_speeds(speeds);
    }
    void base_backwards()
    {
        static double speeds[4] = {-SPEED, -SPEED, -SPEED, -SPEED};
        base_set_wheel_speeds(speeds);
    }
    void base_turn_left()
    {
        static double speeds[4] = {-SPEED, SPEED, -SPEED, SPEED};
        base_set_wheel_speeds(speeds);
    }
    void base_turn_right()
    {
        static double speeds[4] = {SPEED, -SPEED, SPEED, -SPEED};
        base_set_wheel_speeds(speeds);
    }
    void base_strafe_left()
    {
        static double speeds[4] = {SPEED, -SPEED, -SPEED, SPEED};
        base_set_wheel_speeds(speeds);
    }
    void base_strafe_right()
    {
        static double speeds[4] = {-SPEED, SPEED, SPEED, -SPEED};
        base_set_wheel_speeds(speeds);
    }

     void base_forwards_increment()
    {
        robot_vx += SPEED_INCREMENT;
        robot_vx = robot_vx > MAX_SPEED ? MAX_SPEED : robot_vx;
        base_move(robot_vx, robot_vy, robot_vtheta);
    }
    void base_backwards_increment()
    {
        robot_vx -= SPEED_INCREMENT;
        robot_vx = robot_vx < -MAX_SPEED ? -MAX_SPEED : robot_vx;
        base_move(robot_vx, robot_vy, robot_vtheta);
    }
    void base_turn_left_increment()
    {
        robot_vtheta += SPEED_INCREMENT;
        robot_vtheta = robot_vtheta > MAX_SPEED ? MAX_SPEED : robot_vtheta;
        base_move(robot_vx, robot_vy, robot_vtheta);
    }
    void base_turn_right_increment()
    {
        robot_vtheta -= SPEED_INCREMENT;
        robot_vtheta = robot_vtheta < -MAX_SPEED ? -MAX_SPEED : robot_vtheta;
        base_move(robot_vx, robot_vy, robot_vtheta);
    }
    void base_strafe_left_increment()
    {
        robot_vy += SPEED_INCREMENT;
        robot_vy = robot_vy > MAX_SPEED ? MAX_SPEED : robot_vy;
        base_move(robot_vx, robot_vy, robot_vtheta);
    }
    void base_strafe_right_increment()
    {
        robot_vy -= SPEED_INCREMENT;
        robot_vy = robot_vy < -MAX_SPEED ? -MAX_SPEED : robot_vy;
        base_move(robot_vx, robot_vy, robot_vtheta);
    }


};

#endif