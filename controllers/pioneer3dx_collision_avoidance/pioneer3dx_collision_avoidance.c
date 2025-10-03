/*
 * Copyright 1996-2024 Cyberbotics Ltd.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     https://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/*
 * Description:  A controller moving the Pioneer 3-DX and avoiding obstacles.
                 3 LEDs are switched on and off periodically
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <webots/distance_sensor.h>
#include <webots/led.h>
#include <webots/motor.h>
#include <webots/robot.h>

// maximal speed allowed
#define MAX_SPEED 5.24

// how many sensors are on the robot
#define MAX_SENSOR_NUMBER 16

// delay used for the blinking leds
#define DELAY 70

// maximal value returned by the sensors
#define MAX_SENSOR_VALUE 1024

// minimal distance, in meters, for an obstacle to be considered
#define MIN_DISTANCE 1.0

// minimal weight for the robot to turn
#define WHEEL_WEIGHT_THRESHOLD 100

// structure to store the data associated to one sensor
// For each sensor, there is a deivce tag that webots handles.
// the wheel weight influences sensor on left and right wheels
typedef struct {
  WbDeviceTag device_tag;
  double wheel_weight[2];
} SensorData;

// enum to represent the state of the robot
// 3 states of motion, used for changing wheel speed and motion
typedef enum { FORWARD, LEFT, RIGHT } State;

// how much each sensor affects the direction of the robot
// First 8 sensors are mapped to meaningful weights (so0-so7)
// Rest of sensor (so8-so15) are unused (set to {0,0}
// so0 - so3 are mapped to left side and pushing left wheel EX: ({200,0}, {150, 0}
// so4-so7 are right side and push right wheel EX:  ({0, 600}, {0, 300}
static SensorData sensors[MAX_SENSOR_NUMBER] = {
  {.wheel_weight = {150, 0}}, {.wheel_weight = {200, 0}}, {.wheel_weight = {300, 0}}, {.wheel_weight = {600, 0}},
  {.wheel_weight = {0, 600}}, {.wheel_weight = {0, 300}}, {.wheel_weight = {0, 200}}, {.wheel_weight = {0, 150}},
  {.wheel_weight = {0, 0}},   {.wheel_weight = {0, 0}},   {.wheel_weight = {0, 0}},   {.wheel_weight = {0, 0}},
  {.wheel_weight = {0, 0}},   {.wheel_weight = {0, 0}},   {.wheel_weight = {0, 0}},   {.wheel_weight = {0, 0}}};

int main() {
  // necessary to initialize Webots
  wb_robot_init();

  // stores simulation time step
  int time_step = wb_robot_get_basic_time_step();

  // stores device IDs for the wheels
  // grabbing device tages left wheel and right wheel for wheels
  WbDeviceTag left_wheel = wb_robot_get_device("left wheel");
  WbDeviceTag right_wheel = wb_robot_get_device("right wheel");

  // stores device IDs for the LEDs
  // used for debugging/heartbeat
  WbDeviceTag red_led[3];
  red_led[0] = wb_robot_get_device("red led 1");
  red_led[1] = wb_robot_get_device("red led 2");
  red_led[2] = wb_robot_get_device("red led 3");

  char sensor_name[5] = "";
  int i;

  // sets up sensors and stores some info about them
  // dynamically name sensors and enables them
  for (i = 0; i < MAX_SENSOR_NUMBER; ++i) {
    sprintf(sensor_name, "so%d", i);
    sensors[i].device_tag = wb_robot_get_device(sensor_name);
    wb_distance_sensor_enable(sensors[i].device_tag, time_step);
  }

  // sets up wheels
  // set_position to INFINITY means motor runs in velocity mode (not target position)
  wb_motor_set_position(left_wheel, INFINITY);
  wb_motor_set_position(right_wheel, INFINITY);
  wb_motor_set_velocity(left_wheel, 0.0);
  wb_motor_set_velocity(right_wheel, 0.0);


// speed[2] is left/right wheel velocities
// wheel_weight_total[2] is accumulated influence from all sensors
// state (robot starts by  moving forward
  int j, led_number = 0, delay = 0;
  double speed[2] = {0.0, 0.0};
  double wheel_weight_total[2] = {0.0, 0.0};
  double distance, speed_modifier, sensor_value;

  // by default, the robot goes forward
  State state = FORWARD;

  // run simulation
  while (wb_robot_step(time_step) != -1) {
    // initialize speed and wheel_weight_total arrays at the beginning of the loop
    memset(speed, 0, sizeof(double) * 2);
    memset(wheel_weight_total, 0, sizeof(double) * 2);

    for (i = 0; i < MAX_SENSOR_NUMBER; ++i) {
    // sensor value converted to distance estimate (linear approx.)
      sensor_value = wb_distance_sensor_get_value(sensors[i].device_tag);

      // if the sensor doesn't see anything, we don't use it for this round
      if (sensor_value == 0.0)
        speed_modifier = 0.0;
      else {
        // computes the actual distance to the obstacle, given the value returned by the sensor
        // Max sensor value 1024 (sonar sensors return raw value between 0 and 1024)
        // EX: if sensor value is 0 then distance = 5.0 * (1.0 - 0) = 5.0 (obstacle is far away or no obstacle)
        // Another example is sensor_value = 1024 -> distance = 5.0 * (1.0 - 1) = 0 m (objectr right on top of sensor)
        distance = 5.0 * (1.0 - (sensor_value / MAX_SENSOR_VALUE));  // lookup table inverse.

        // if the obstacle is close enough, we may want to turn
        // here we compute how much this sensor will influence the direction of the robot
        // safety buble at 1.0 meters
        // EX of speed_modifier. if obstacle is right at1.0m -> (1-(1/1)) = 0.0 no effect
        // If obstacle is 0.5 m away 1 - (0.5/1) = 0.5 medium influence 
        // if obstacle is 0.0 m or touching then 1 - (0/1) = 1.0 and max influenceI I 
        if (distance < MIN_DISTANCE)
          speed_modifier = 1 - (distance / MIN_DISTANCE);
        else
          speed_modifier = 0.0;
      }

      // add the modifier for both wheels
      // Depending on speed_modifier, the wheel influence vector {left, right} will be changed.
      // if left side sensor has {600,0} then speed modifier is 0.5, it contributes 600 * 0.5 = 300 to left wheel total
      // this is done for each sensor (0 - 15). 
      // wheel_weight_total[0] is cumulative pressure on left wheel
      // wheel_weight_total[1] is cumulative pressure on right wheel.Th
      for (j = 0; j < 2; ++j)
        wheel_weight_total[j] += sensors[i].wheel_weight[j] * speed_modifier;
    }

    // (very) simplistic state machine to handle the direction of the robot
    // Three different states: FORWARD (driving straight), LEFT, and RIGHT
    // Sensors (wheel_weight_total[0] and wheel_weight_total[1] are used for detecting obstacles on left and right sides)
    switch (state) {
      // when the robot is going forward, it will start turning in either direction when an obstacle is close enough
      // first if statement is for left-side sensos trigger (left wheel goes forward slowly, right wheel backward (speed[0] left, speed[1] right)
      case FORWARD:
        if (wheel_weight_total[0] > WHEEL_WEIGHT_THRESHOLD) {
          speed[0] = 0.7 * MAX_SPEED;
          speed[1] = -0.7 * MAX_SPEED;
          state = LEFT;
          // if right-side sensors trigger, turns right in mirrored way
        } else if (wheel_weight_total[1] > WHEEL_WEIGHT_THRESHOLD) {
          speed[0] = -0.7 * MAX_SPEED;
          speed[1] = 0.7 * MAX_SPEED;
          state = RIGHT;
        } else {
        // Go forward at full speed
          speed[0] = MAX_SPEED;
          speed[1] = MAX_SPEED;
        }
        break;
      // when the robot has started turning, it will go on in the same direction until no more obstacle are in sight
      // this will prevent the robot from being caught in a loop going left, then right, then left, and so on.
      
      case LEFT:
      // once again if wheel weight total for left is greater than 100 threshold, it will keep turning left
      // or if wheel weight total of right is greater than 100 threshold, keeps turning left
      // otherwise, if no obstacle then keep moving forward
        if (wheel_weight_total[0] > WHEEL_WEIGHT_THRESHOLD || wheel_weight_total[1] > WHEEL_WEIGHT_THRESHOLD) {
          speed[0] = 0.7 * MAX_SPEED;
          speed[1] = -0.7 * MAX_SPEED;
        } else {
          speed[0] = MAX_SPEED;
          speed[1] = MAX_SPEED;
          state = FORWARD;
        }
        break;
       // For right state, it is symmetric to LEFT case. Keeps turning right until both sensors are clear. Resumes forward
      case RIGHT:
        if (wheel_weight_total[0] > WHEEL_WEIGHT_THRESHOLD || wheel_weight_total[1] > WHEEL_WEIGHT_THRESHOLD) {
          speed[0] = -0.7 * MAX_SPEED;
          speed[1] = 0.7 * MAX_SPEED;
        } else {
          speed[0] = MAX_SPEED;
          speed[1] = MAX_SPEED;
          state = FORWARD;
        }
        break;
    }

    // the three red LEDs are swicthed on and off periodically
    // delay counter (incrementes each simulation step)
    // if delay is euqal to 70 (delay for blinking leds):
    // switches off led red led 0, increments led number (to 1 after first run). led number is 
    ++delay;
    if (delay == DELAY) {
      wb_led_set(red_led[led_number], 0); // turns off current LED
      ++led_number;
      led_number = led_number % 3; // cycles through LEDs (0,1,2)
      wb_led_set(red_led[led_number], 1); // turns on next LED
      delay = 0; // resete counter 
    }
    // sets the motor speeds (after running switch case)
    wb_motor_set_velocity(left_wheel, speed[0]);
    wb_motor_set_velocity(right_wheel, speed[1]);
  }

  wb_robot_cleanup();

  return 0;
}
