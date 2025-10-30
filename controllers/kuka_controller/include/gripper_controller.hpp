#ifndef GRIPPER_CONTROLLER_HPP
#define GRIPPER_CONTROLLER_HPP
#include "webots/Motor.hpp"
#define LEFT 0
#define RIGHT 1

#define MIN_POS 0.0
#define MAX_POS 0.025
#define OFFSET_WHEN_LOCKED 0.021

class GripperController {
 public:
  GripperController() {}
  ~GripperController() {}
  void gripper_init(webots::Motor *finger) {
    fingers = finger;
    fingers->setVelocity(0.03);
  }

  void gripper_grip() {
    fingers->setPosition(MIN_POS);
  }

  void gripper_release() {
    fingers->setPosition(MAX_POS);
  }

  void gripper_set_gap(double gap) {
    double v = std::max(0.5 * (gap - OFFSET_WHEN_LOCKED), MIN_POS);
    v = std::min(v, MAX_POS);
    fingers->setPosition(v);
  }

 private:
  webots::Motor *fingers;
};



#endif 