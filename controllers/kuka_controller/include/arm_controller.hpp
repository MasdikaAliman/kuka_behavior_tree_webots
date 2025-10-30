#ifndef ARM_CONTROLLER_HPP
#define ARM_CONTROLLER_HPP

#include "webots/Motor.hpp"
#include "webots/Robot.hpp"

enum Arm
{
    ARM1,
    ARM2,
    ARM3,
    ARM4,
    ARM5
};
enum Orientation
{
    ARM_BACK_RIGHT,
    ARM_RIGHT,
    ARM_FRONT_RIGHT,
    ARM_FRONT,
    ARM_FRONT_LEFT,
    ARM_LEFT,
    ARM_BACK_LEFT,
    ARM_MAX_SIDE
};

enum Height
{
    ARM_BACK_PLATE_LOW,
    ARM_BACK_PLATE_HIGH,
    ARM_RESET,
    ARM_FRONT_CARDBOARD_BOX,
    ARM_HANOI_PREPARE,
    ARM_FRONT_PLATE,
    ARM_FRONT_FLOOR,
    ARM_PICK_GREEN_CUBE,
    ARM_PLACE_GREEN_CUBE_PLATE_LOW,
    ARM_PICK_RED_CUBE,
    ARM_PLACE_RED_CUBE_PLATE_LOW,
    ARM_MAX_HEIGHT
};

class ArmController
{
public:
    ArmController() {}
    ~ArmController() {}
    void arm_init(webots::Motor *arm1, webots::Motor *arm2,
                  webots::Motor *arm3, webots::Motor *arm4, webots::Motor *arm5)
    {
        arm_elements.reserve(5);
        arm_elements.push_back(arm1);
        arm_elements.push_back(arm2);
        arm_elements.push_back(arm3);
        arm_elements.push_back(arm4);
        arm_elements.push_back(arm5);

        arm_elements[ARM2]->setVelocity(0.5);
        arm_set_height(ARM_RESET);
        arm_set_orientation(ARM_FRONT);
    }

    void arm_reset_position()
    {
        arm_set_height(ARM_RESET);
        arm_set_orientation(ARM_FRONT);
    }

    void arm_set_height(enum Height height)
    {
        switch (height)
        {
        case ARM_FRONT_FLOOR:
            arm_elements[ARM2]->setPosition(-0.97);
            arm_elements[ARM3]->setPosition(-1.55);
            arm_elements[ARM4]->setPosition(-0.61);
            arm_elements[ARM5]->setPosition(0.0);
            break;
        case ARM_FRONT_PLATE:
            arm_elements[ARM2]->setPosition(-0.62);
            arm_elements[ARM3]->setPosition(-0.98);
            arm_elements[ARM4]->setPosition(-1.53);
            arm_elements[ARM5]->setPosition(0.0);
            break;

        case ARM_PICK_GREEN_CUBE:
            arm_elements[ARM2]->setPosition(-0.1);
            arm_elements[ARM3]->setPosition(-0.9);
            arm_elements[ARM4]->setPosition(-1.2);
            arm_elements[ARM5]->setPosition(0);
            break;

        case ARM_PLACE_GREEN_CUBE_PLATE_LOW:
            arm_elements[ARM2]->setPosition(0.92);
            arm_elements[ARM3]->setPosition(0.76);
            arm_elements[ARM4]->setPosition(1.7);
            arm_elements[ARM5]->setPosition(0.0);
        
            break;

        case ARM_PICK_RED_CUBE:
            arm_elements[ARM2]->setPosition(-0.1);
            arm_elements[ARM3]->setPosition(-0.95);
            arm_elements[ARM4]->setPosition(-1.2);
            arm_elements[ARM5]->setPosition(0);
            break;

        case ARM_PLACE_RED_CUBE_PLATE_LOW:
            arm_elements[ARM2]->setPosition(0.92);
            arm_elements[ARM3]->setPosition(0.76);
            arm_elements[ARM4]->setPosition(1.7);
            arm_elements[ARM5]->setPosition(0.0);
            arm_elements[ARM1]->setPosition(0.2);
            break;

        case ARM_FRONT_CARDBOARD_BOX:
            arm_elements[ARM2]->setPosition(0.0);
            arm_elements[ARM3]->setPosition(-1.05);
            arm_elements[ARM4]->setPosition(-1.33);
            arm_elements[ARM5]->setPosition(0.0);
            break;
        case ARM_RESET:
            arm_elements[ARM2]->setPosition(1.57);
            arm_elements[ARM3]->setPosition(-2.635);
            arm_elements[ARM4]->setPosition(1.78);
            arm_elements[ARM5]->setPosition(0.0);
            break;
        case ARM_BACK_PLATE_HIGH:
            arm_elements[ARM2]->setPosition(0.678);
            arm_elements[ARM3]->setPosition(0.682);
            arm_elements[ARM4]->setPosition(1.74);
            arm_elements[ARM5]->setPosition(0.0);
            break;
        case ARM_BACK_PLATE_LOW:
            arm_elements[ARM2]->setPosition(0.92);
            arm_elements[ARM3]->setPosition(0.42);
            arm_elements[ARM4]->setPosition(1.78);
            arm_elements[ARM5]->setPosition(0.0);
            break;

        case ARM_HANOI_PREPARE:
            arm_elements[ARM2]->setPosition(-0.4);
            arm_elements[ARM3]->setPosition(-1.2);
            arm_elements[ARM4]->setPosition(-M_PI_2);
            arm_elements[ARM5]->setPosition(M_PI_2);
            break;

        default:
            break;
        }

        current_height = height;
    }

    void arm_set_orientation(enum Orientation orientation)
    {
        switch (orientation)
        {
        case ARM_BACK_LEFT:
            arm_elements[ARM1]->setPosition(-2.949);
            break;
        case ARM_LEFT:
            arm_elements[ARM1]->setPosition(-M_PI_2);
            break;
        case ARM_FRONT_LEFT:
            arm_elements[ARM1]->setPosition(-0.2);
            break;
        case ARM_FRONT:
            arm_elements[ARM1]->setPosition(0.0);
            break;
        case ARM_FRONT_RIGHT:
            arm_elements[ARM1]->setPosition(0.2);
            break;
        case ARM_RIGHT:
            arm_elements[ARM1]->setPosition(M_PI_2);
            break;
        case ARM_BACK_RIGHT:
            arm_elements[ARM1]->setPosition(2.949);
            break;
        default:
            fprintf(stderr, "arm_set_side() called with a wrong argument\n");
            return;
        }
        current_orientation = orientation;
    }

    double arm_get_sub_arm_length(enum Arm arm)
    {
        switch (arm)
        {
        case ARM1:
            return 0.253;
        case ARM2:
            return 0.155;
        case ARM3:
            return 0.135;
        case ARM4:
            return 0.081;
        case ARM5:
            return 0.105;
        }
        return 0.0;
    }

    void arm_invers_kinematic(double x, double y, double z)
    {
        double y1 = sqrt(x * x + y * y);
        double z1 = z + arm_get_sub_arm_length(ARM4) + arm_get_sub_arm_length(ARM5) - arm_get_sub_arm_length(ARM1);

        double a = arm_get_sub_arm_length(ARM2);
        double b = arm_get_sub_arm_length(ARM3);
        double c = sqrt(y1 * y1 + z1 * z1);

        double alpha = -asin(x / y1);
        double beta = -(M_PI_2 - acos((a * a + c * c - b * b) / (2.0 * a * c)) - atan(z1 / y1));
        double gamma = -(M_PI - acos((a * a + b * b - c * c) / (2.0 * a * b)));
        double delta = -(M_PI + (beta + gamma));
        double epsilon = M_PI_2 + alpha;

        arm_elements[ARM1]->setPosition(alpha);
        arm_elements[ARM2]->setPosition(beta);
        arm_elements[ARM3]->setPosition(gamma);
        arm_elements[ARM4]->setPosition(delta);
        arm_elements[ARM5]->setPosition(epsilon);
    }

    void arm_increase_height()
    {
        new_height = static_cast<Height>(static_cast<int>(current_height) + 1);

        // Prevents from going beyond index.
        if (new_height >= ARM_MAX_HEIGHT)
            new_height = static_cast<Height>(static_cast<int>(ARM_MAX_HEIGHT) - 1);

        // Prevents self-colliding poses.
        if (new_height == ARM_FRONT_FLOOR)
        {
            if (current_orientation == ARM_BACK_LEFT || current_orientation == ARM_BACK_RIGHT)
                new_height = current_height;
        }

        arm_set_height(new_height);
    }

    void arm_decrease_height()
    {
        new_height = static_cast<Height>(static_cast<int>(current_height) - 1);
        if (static_cast<int>(new_height) < 0)
            new_height = static_cast<Height>(0);
        arm_set_height(new_height);
    }

    void arm_increase_orientation()
    {
        new_orientation = static_cast<Orientation>(static_cast<int>(current_orientation) + 1);

        // Prevents from going beyond index.
        if (new_orientation >= ARM_MAX_SIDE)
            new_orientation = static_cast<Orientation>(static_cast<int>(ARM_MAX_SIDE) - 1);

        // Prevents self-colliding poses.
        if (new_orientation == ARM_BACK_LEFT)
        {
            if (current_height == ARM_FRONT_FLOOR)
                new_orientation = current_orientation;
        }

        arm_set_orientation(new_orientation);
    }

    void arm_decrease_orientation()
    {
        new_orientation = static_cast<Orientation>(static_cast<int>(current_orientation) - 1);

        // Prevents from going beyond index.
        if ((int)new_orientation < 0)
            new_orientation = static_cast<Orientation>(0);

        // Prevents self-colliding poses.
        if (new_orientation == ARM_BACK_RIGHT)
        {
            if (current_height == ARM_FRONT_FLOOR)
                new_orientation = current_orientation;
        }

        arm_set_orientation(new_orientation);
    }

    void arm_set_link_orientation(enum Arm arm, double radian)
    {
        arm_elements[arm]->setPosition(radian);
    }

private:
    enum Height current_height = ARM_RESET;
    enum Orientation current_orientation = ARM_FRONT;
    std::vector<webots::Motor *> arm_elements;
    enum Height new_height;
    enum Orientation new_orientation;
};

#endif