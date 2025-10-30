// File:          kuku_controller.cpp
// Date:
// Description:
// Author: masdikaaliman
// Modifications:

#include <webots/Robot.hpp>
#include "webots/Keyboard.hpp"
#include "webots/GPS.hpp"
#include "webots/InertialUnit.hpp"

#include "base_controller.hpp"
#include "arm_controller.hpp"
#include "gripper_controller.hpp"
#include "actionBT.hpp"
#include "icecream.hpp"

#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/behavior_tree.h"

#include "behaviortree_cpp/loggers/groot2_publisher.h"



#define TIME_STEP 8

using namespace webots;

// #define USE_KEYBOARD
// #define USE_FSM
#define USE_BEHAVIOR_TREE

#ifdef USE_FSM
// FSM States
enum State
{
  STATE_INITIAL,
  STATE_NAVIGATE_TO_GREEN,
  STATE_PICK_UP_GREEN,
  STATE_PLACE_GREEN,
  STATE_NAVIGATE_TO_RED,
  STATE_PICK_UP_RED,
  STATE_PLACE_RED,
  STATE_RETURN_HOME,
  STATE_COMPLETED
};

const Position GREEN_CUBE_POS = {-1.5, 0.0, M_PI}; // Target for green cube
const Position RED_CUBE_POS = {1.5, 0.0, 0.0};     // Target for red cube
const Position HOME_POS = {0, -2.15, 0.0};         // Return home position

#endif

// Global Class
Robot *robot = nullptr;
GPS *gps = nullptr;
InertialUnit *imu = nullptr;
BaseController *base = nullptr;
ArmController *arm_robot = nullptr;
GripperController *gripper = nullptr;

// Behavior Tree
std::unique_ptr<BT::Tree> tree;
 std::shared_ptr<BT::Groot2Publisher> groot_publisher;
// Add these to your createFactoryBT function:
void createFactoryBT(BT::BehaviorTreeFactory &factory)
{
  factory.registerNodeType<GoToPosition>("GoToPosition");
  factory.registerNodeType<PickUpCube>("PickUpCube");
  factory.registerNodeType<PlaceCube>("PlaceCube");
  factory.registerNodeType<ResetArmPosition>("ResetArmPosition");
  factory.registerNodeType<IsTargetReached>("IsTargetReached");

  tree = std::make_unique<BT::Tree>(factory.createTreeFromFile("./config/kuka_bt.xml"));
  groot_publisher = std::make_shared<BT::Groot2Publisher>(*tree);
}

static void step()
{
  if (robot->step(TIME_STEP) == -1)
  {
    robot->stepEnd();
    exit(EXIT_SUCCESS);
  }
}

static void passive_wait(double sec)
{
  double start_time = robot->getTime();
  do
  {
    step();
  } while (start_time + sec > robot->getTime());
}

int main(int argc, char **argv)
{
  // create the Robot instance.
  robot = new Robot();

  Motor *fl = robot->getMotor("wheel1");
  Motor *fr = robot->getMotor("wheel2");
  Motor *rl = robot->getMotor("wheel3");
  Motor *rr = robot->getMotor("wheel4");

  base = new BaseController();
  base->init_motor(fl, fr, rl, rr);

  Motor *link1 = robot->getMotor("arm1");
  Motor *link2 = robot->getMotor("arm2");
  Motor *link3 = robot->getMotor("arm3");
  Motor *link4 = robot->getMotor("arm4");
  Motor *link5 = robot->getMotor("arm5");

  Motor *finger = robot->getMotor("finger::left");

  gripper = new GripperController();
  gripper->gripper_init(finger);
  arm_robot = new ArmController();
  arm_robot->arm_init(link1, link2, link3, link4, link5);

  int timeStep = (int)robot->getBasicTimeStep();

  Keyboard *keyboard = robot->getKeyboard();
  keyboard->enable(timeStep);
  int lastKey = 0;

  // gps and compass
  gps = robot->getGPS("gps");
  gps->enable(timeStep);
  imu = robot->getInertialUnit("imu");
  imu->enable(timeStep);

#ifdef USE_FSM
  // FSM Variables
  State currentState = STATE_INITIAL;
  State nextState = STATE_NAVIGATE_TO_GREEN;
  double targetX = 0.0;
  double targetY = 0.0;
  double targetTheta = 0.0;
  bool targetReached = false;
  int taskCounter = 0;
#endif


#ifdef USE_BEHAVIOR_TREE
  BT::BehaviorTreeFactory factory;
  createFactoryBT(factory);
#endif

  while (robot->step(timeStep) != -1)
  {

#ifdef USE_BEHAVIOR_TREE
    if (!tree)
    {
      printf("Error: Behavior tree not initialized\n");
      return -1;
    }

    // Tick the tree
    BT::NodeStatus status = tree->tickOnce();

    if (status == BT::NodeStatus::SUCCESS)
    {
      printf("Behavior Tree execution completed successfully!\n");
      // Optionally reset the tree for another run
      tree->haltTree();
    }
    else if (status == BT::NodeStatus::RUNNING)
    {
      // Tree is still running, continue ticking
    }
    else if (status == BT::NodeStatus::FAILURE)
    {
      printf("Behavior Tree execution failed!\n");
      tree->haltTree();
    }
#endif

#ifdef USE_FSM

    const double *gps_values = gps->getValues();       // Array of 3 values: [x, y, z]
    const double *rpy_values = imu->getRollPitchYaw(); // Array of 3 values: [roll, pitch, yaw]

    // Navigation logic (same as original)
    double errorX = targetX - gps_values[0];
    double errorY = targetY - gps_values[1];
    double errorTheta = targetTheta - rpy_values[2];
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
    targetReached = (distance < 0.01 && fabs(errorTheta) < 2 * (M_PI / 180.0));

    // FSM Logic
    switch (currentState)
    {
    case STATE_INITIAL:
      printf("FSM: Starting Initial State\n");
      currentState = nextState;
      break;

    case STATE_NAVIGATE_TO_GREEN:
      if (targetReached)
      {
        printf("FSM: Reached Green Cube Position\n");
        base->base_reset();
        passive_wait(1.0);
        currentState = STATE_PICK_UP_GREEN;
      }
      else
      {
        // Set navigation target if not already set
        if (fabs(targetX - GREEN_CUBE_POS.x) > 0.01 || fabs(targetY - GREEN_CUBE_POS.y) > 0.01)
        {
          targetX = GREEN_CUBE_POS.x;
          targetY = GREEN_CUBE_POS.y;
          targetTheta = GREEN_CUBE_POS.theta;
        }
      }
      break;

    case STATE_PICK_UP_GREEN:
      printf("FSM: Picking up Green Cube\n");
      gripper->gripper_release();
      arm_robot->arm_set_height(ARM_PICK_GREEN_CUBE);
      passive_wait(3.0);
      gripper->gripper_grip();
      passive_wait(1.0);
      currentState = STATE_PLACE_GREEN;
      break;

    case STATE_PLACE_GREEN:
      printf("FSM: Placing Green Cube\n");
      arm_robot->arm_set_height(ARM_PLACE_GREEN_CUBE_PLATE_LOW);
      passive_wait(3.0);
      gripper->gripper_release();
      passive_wait(1.0);
      arm_robot->arm_reset_position();
      passive_wait(2.0);
      nextState = STATE_NAVIGATE_TO_RED;
      currentState = STATE_NAVIGATE_TO_RED;
      break;

    case STATE_NAVIGATE_TO_RED:
      if (targetReached)
      {
        printf("FSM: Reached Red Cube Position\n");
        base->base_reset();
        passive_wait(1.0);
        currentState = STATE_PICK_UP_RED;
      }
      else
      {
        // Set navigation target if not already set
        if (fabs(targetX - RED_CUBE_POS.x) > 0.01 || fabs(targetY - RED_CUBE_POS.y) > 0.01)
        {
          targetX = RED_CUBE_POS.x;
          targetY = RED_CUBE_POS.y;
          targetTheta = RED_CUBE_POS.theta;
        }
      }
      break;

    case STATE_PICK_UP_RED:
      printf("FSM: Picking up Red Cube\n");
      gripper->gripper_release();
      arm_robot->arm_set_height(ARM_PICK_RED_CUBE); // Assuming same height for red cube
      passive_wait(3.0);
      gripper->gripper_grip();
      passive_wait(1.0);
      currentState = STATE_PLACE_RED;
      break;

    case STATE_PLACE_RED:
      printf("FSM: Placing Red Cube\n");
      arm_robot->arm_set_height(ARM_PLACE_RED_CUBE_PLATE_LOW); // Assuming same placement height
      passive_wait(3.0);
      gripper->gripper_release();
      passive_wait(1.0);
      arm_robot->arm_reset_position();
      passive_wait(2.0);
      nextState = STATE_RETURN_HOME;
      currentState = STATE_RETURN_HOME;
      break;

    case STATE_RETURN_HOME:
      if (targetReached)
      {
        printf("FSM: Reached Home Position\n");
        base->base_reset();
        passive_wait(1.0);
        currentState = STATE_COMPLETED;
      }
      else
      {
        // Set navigation target if not already set
        if (fabs(targetX - HOME_POS.x) > 0.01 || fabs(targetY - HOME_POS.y) > 0.01)
        {
          targetX = HOME_POS.x;
          targetY = HOME_POS.y;
          targetTheta = HOME_POS.theta;
        }
      }
      break;

    case STATE_COMPLETED:
      printf("FSM: All tasks completed. Returning to start position.\n");
      // You could reset the FSM here if needed for continuous operation
      // For now, just stay in completed state
      break;
    }

#endif

#ifdef USE_KEYBOARD
    int key = keyboard->getKey();
    if (key >= 0 && key != lastKey)
    {
      switch (key)
      {
      case Keyboard::UP:
        base->base_forwards_increment();
        break;
      case Keyboard::DOWN:
        base->base_backwards_increment();
        break;
      case Keyboard::LEFT:
        base->base_strafe_left_increment();
        break;
      case Keyboard::RIGHT:
        base->base_strafe_right_increment();
        break;
      case Keyboard::PAGEUP:
        base->base_turn_left_increment();
        break;
      case Keyboard::PAGEDOWN:
        base->base_turn_right_increment();
        break;
      case webots::Keyboard::UP | webots::Keyboard::SHIFT:
        printf("Increase arm height\n");
        arm_robot->arm_increase_height();
        break;
      case webots::Keyboard::DOWN | webots::Keyboard::SHIFT:
        printf("Decrease arm height\n");
        arm_robot->arm_decrease_height();
        break;
      case webots::Keyboard::RIGHT | webots::Keyboard::SHIFT:
        printf("Increase arm orientation\n");
        arm_robot->arm_increase_orientation();
        break;
      case webots::Keyboard::LEFT | webots::Keyboard::SHIFT:
        printf("Decrease arm orientation\n");
        arm_robot->arm_decrease_orientation();
        break;

      default:
        break;
      }
    }
    lastKey = key;
#endif
  };

  delete robot;
  return 0;
}