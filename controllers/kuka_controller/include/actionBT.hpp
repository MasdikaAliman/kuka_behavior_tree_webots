// Cube positions
#ifndef ACTION_BT_HPP
#define ACTION_BT_HPP
#include "behaviortree_cpp/behavior_tree.h"
#include "base_controller.hpp"
#include "gripper_controller.hpp"
#include "arm_controller.hpp"
#include "webots/GPS.hpp"
#include "webots/InertialUnit.hpp"
#include "webots/Robot.hpp"

extern webots::Robot *robot;
extern webots::GPS *gps;
extern webots::InertialUnit *imu;
extern BaseController *base;
extern ArmController *arm_robot;
extern GripperController *gripper;

struct Position
{
    double x, y, theta;
};

// Template specialization to converts a string to Position.
namespace BT
{
    template <> inline Position convertFromString(StringView str)
    {
        // We expect real numbers separated by semicolons or commas
        auto parts = splitString(str, ';');
        if (parts.size() != 3) {
            // Try comma as separator
            parts = splitString(str, ',');
            if (parts.size() != 3) {
                throw RuntimeError("Position string must have 3 values (x;y;theta or x,y,theta)");
            }
        }
        
        Position output;
        output.x = convertFromString<double>(parts[0]);
        output.y = convertFromString<double>(parts[1]);
        output.theta = convertFromString<double>(parts[2]);
        return output;
    }
} // end namespace BT

class GoToPosition : public BT::StatefulActionNode
{
private:
    Position target_pos;
    double tolerance = 0.02;

public:
    GoToPosition(const std::string &name, const BT::NodeConfig &config)
        : BT::StatefulActionNode(name, config) {}

    // Overrid function BT
    static BT::PortsList providedPorts()
    {
        return {
            BT::InputPort<Position>("target_pos", "Target position to navigate to"),
            BT::InputPort<double>("tolerance", 0.02, "Tolerance for reaching target")};
    }

    BT::NodeStatus onStart() override;
    void onHalted() override;
    BT::NodeStatus onRunning() override;
};

BT::NodeStatus GoToPosition::onStart()
{
    if (!getInput<Position>("target_pos", target_pos))
    {
        throw BT::RuntimeError("missing required input target_pos");
    }

    if (!getInput<double>("tolerance", tolerance))
    {
        tolerance = 0.02; // default value
    }

    printf("GoToPosition: Moving to (%.2f, %.2f, %.2f)\n", target_pos.x, target_pos.y, target_pos.theta);
    printf("Tolerance: %.2f\n", tolerance);
    return BT::NodeStatus::RUNNING;
}

void GoToPosition::onHalted()
{
    printf("GoToPosition Halted\n");
    base->base_reset();
}

BT::NodeStatus GoToPosition::onRunning()
{
    const double *gps_values = gps->getValues();
    const double *rpy_values = imu->getRollPitchYaw();

    double errorX = target_pos.x - gps_values[0];
    double errorY = target_pos.y - gps_values[1];
    double errorTheta = target_pos.theta - rpy_values[2];
    double distance = sqrt(errorX * errorX + errorY * errorY);

    while (errorTheta > M_PI)
        errorTheta -= 2 * M_PI;
    while (errorTheta < -M_PI)
        errorTheta += 2 * M_PI;

    double outputVel = distance * 0.5;
    double vx = outputVel * (errorX / distance);
    double vy = outputVel * (errorY / distance);

    double vel_local_x = vx * cos(rpy_values[2]) + vy * sin(rpy_values[2]);
    double vel_local_y = -vx * sin(rpy_values[2]) + vy * cos(rpy_values[2]);

    vel_local_x = vel_local_x > MAX_SPEED ? MAX_SPEED : (vel_local_x < -MAX_SPEED && vel_local_x < 0) ? -MAX_SPEED
                                                                                                      : vel_local_x;
    vel_local_y = vel_local_y > MAX_SPEED ? MAX_SPEED : (vel_local_y < -MAX_SPEED && vel_local_y < 0) ? -MAX_SPEED
                                                                                                      : vel_local_y;

    base->base_move(vel_local_x, vel_local_y, errorTheta);

    // Check if target reached
    bool targetReached = (distance < tolerance && fabs(errorTheta) < 2 * (M_PI / 180.0));

    if (targetReached)
    {
        base->base_reset();
        printf("BT: Navigation completed. Reached target.\n");
        return BT::NodeStatus::SUCCESS;
    }

    return BT::NodeStatus::RUNNING;
}

// PickUpCube Action Node
class PickUpCube : public BT::StatefulActionNode
{
public:
    enum class PickState { INIT, RELEASE_GRIPPER, MOVE_ARM_DOWN, GRAB_CUBE, COMPLETE };

    PickUpCube(const std::string& name, const BT::NodeConfig& config) :
        StatefulActionNode(name, config), current_state_(PickState::INIT) {}

    static BT::PortsList providedPorts() {
        return {};
    }

    BT::NodeStatus onStart() override {
        printf("BT: Starting cube pickup sequence\n");
        current_state_ = PickState::INIT;
        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override {
        switch(current_state_) {
            case PickState::INIT:
                printf("BT: Initiating cube pickup\n");
                gripper->gripper_release();
                current_state_ = PickState::MOVE_ARM_DOWN;
                break;

            case PickState::MOVE_ARM_DOWN:
                arm_robot->arm_set_height(ARM_PICK_GREEN_CUBE);
                current_state_ = PickState::GRAB_CUBE;
                start_time_ = robot->getTime();
                break;

            case PickState::GRAB_CUBE:
                if (robot->getTime() - start_time_ >= 3.0) {
                    gripper->gripper_grip();
                    current_state_ = PickState::COMPLETE;
                    start_time_ = robot->getTime();
                }
                break;

            case PickState::COMPLETE:
                if (robot->getTime() - start_time_ >= 1.0) {
                    printf("BT: Cube pickup completed\n");
                    return BT::NodeStatus::SUCCESS;
                }
                break;
        }
        return BT::NodeStatus::RUNNING;
    }

    void onHalted() override {
        printf("BT: Cube pickup halted\n");
        current_state_ = PickState::INIT;
    }

private:
    PickState current_state_;
    double start_time_ = 0.0;
};

// PlaceCube Action Node
class PlaceCube : public BT::StatefulActionNode
{
public:
    enum class PlaceState { INIT, MOVE_ARM_UP, RELEASE_CUBE, RESET_ARM, COMPLETE };

    PlaceCube(const std::string& name, const BT::NodeConfig& config) :
        StatefulActionNode(name, config), current_state_(PlaceState::INIT) {}

    static BT::PortsList providedPorts() {
        return {};
    }

    BT::NodeStatus onStart() override {
        printf("BT: Starting cube placement sequence\n");
        current_state_ = PlaceState::INIT;
        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override {
        switch(current_state_) {
            case PlaceState::INIT:
                printf("BT: Initiating cube placement\n");
                current_state_ = PlaceState::MOVE_ARM_UP;
                break;

            case PlaceState::MOVE_ARM_UP:
                arm_robot->arm_set_height(ARM_PLACE_GREEN_CUBE_PLATE_LOW);
                current_state_ = PlaceState::RELEASE_CUBE;
                start_time_ = robot->getTime();
                break;

            case PlaceState::RELEASE_CUBE:
                if (robot->getTime() - start_time_ >= 3.0) {
                    gripper->gripper_release();
                    current_state_ = PlaceState::RESET_ARM;
                    start_time_ = robot->getTime();
                }
                break;

            case PlaceState::RESET_ARM:
                if (robot->getTime() - start_time_ >= 1.0) {
                    arm_robot->arm_reset_position();
                    current_state_ = PlaceState::COMPLETE;
                    start_time_ = robot->getTime();
                }
                break;

            case PlaceState::COMPLETE:
                if (robot->getTime() - start_time_ >= 2.0) {
                    printf("BT: Cube placement completed\n");
                    return BT::NodeStatus::SUCCESS;
                }
                break;
        }
        return BT::NodeStatus::RUNNING;
    }

    void onHalted() override {
        printf("BT: Cube placement halted\n");
        current_state_ = PlaceState::INIT;
    }

private:
    PlaceState current_state_;
    double start_time_ = 0.0;
};

// ResetArmPosition Action Node
class ResetArmPosition : public BT::StatefulActionNode
{
public:
    enum class ResetState { INIT, MOVING, COMPLETE };

    ResetArmPosition(const std::string& name, const BT::NodeConfig& config) :
        StatefulActionNode(name, config), current_state_(ResetState::INIT) {}

    static BT::PortsList providedPorts() {
        return {};
    }

    BT::NodeStatus onStart() override {
        printf("BT: Starting arm reset sequence\n");
        current_state_ = ResetState::INIT;
        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override {
        switch(current_state_) {
            case ResetState::INIT:
                printf("BT: Resetting arm to home position\n");
                arm_robot->arm_reset_position();
                current_state_ = ResetState::MOVING;
                start_time_ = robot->getTime();
                break;

            case ResetState::MOVING:
                if (robot->getTime() - start_time_ >= 2.0) {
                    current_state_ = ResetState::COMPLETE;
                    start_time_ = robot->getTime();
                }
                break;

            case ResetState::COMPLETE:
                if (robot->getTime() - start_time_ >= 1.0) {
                    printf("BT: Arm reset completed\n");
                    return BT::NodeStatus::SUCCESS;
                }
                break;
        }
        return BT::NodeStatus::RUNNING;
    }

    void onHalted() override {
        printf("BT: Arm reset halted\n");
        current_state_ = ResetState::INIT;
    }

private:
    ResetState current_state_;
    double start_time_ = 0.0;
};

// IsTargetReached Condition Node
class IsTargetReached : public BT::ConditionNode
{
public:
    IsTargetReached(const std::string& name, const BT::NodeConfig& config) :
        BT::ConditionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return { BT::InputPort<Position>("target_position", "Target position to check") };
    }

    BT::NodeStatus tick() override {
        Position target_pos;
        if (!getInput<Position>("target_position", target_pos)) {
            return BT::NodeStatus::FAILURE;
        }

        const double *gps_values = gps->getValues();
        const double *rpy_values = imu->getRollPitchYaw();

        double errorX = target_pos.x - gps_values[0];
        double errorY = target_pos.y - gps_values[1];
        double errorTheta = target_pos.theta - rpy_values[2];
        double distance = sqrt(errorX * errorX + errorY * errorY);

        while (errorTheta > M_PI)
            errorTheta -= 2 * M_PI;
        while (errorTheta < -M_PI)
            errorTheta += 2 * M_PI;

        bool targetReached = (distance < 0.01 && fabs(errorTheta) < 2 * (M_PI / 180.0));

        return targetReached ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }
};

#endif