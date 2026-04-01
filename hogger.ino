#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rcl/error_handling.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/int16_multi_array.h>
#include <Arduino.h>

// --- Motor Pin Definitions ---
const int pwm_planetary = 12;  // Planetary motor PWM (linear.x control)
const int pwm_johnson = 25;    // Johnson motor PWM (angular.z control)
const int dir_planetary = 13;  // Planetary motor direction
const int dir_johnson = 26;     // Johnson motor direction
const int ledb = 2;            // LED for error indication

// --- ROS2 Structures ---
rcl_subscription_t subscriber;
rcl_publisher_t pwm_publisher;
rclc_executor_t executor;
rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;
geometry_msgs__msg__Twist cmd_msg;
std_msgs__msg__Int16MultiArray pwm_msg;

// --- Error Handling Macros ---
#define RCCHECK(fn) \
  { \
    rcl_ret_t temp_rc = fn; \
    if ((temp_rc != RCL_RET_OK)) { error_loop(); } \
  }
#define RCSOFTCHECK(fn) \
  { \
    rcl_ret_t temp_rc = fn; \
    if ((temp_rc != RCL_RET_OK)) {} \
  }

// --- Function Prototypes ---
void subscription_callback(const void *msgin);
void control_planetary_motor(int16_t speed);
void control_johnson_motor(int16_t speed);
void error_loop();

// --- Current motor speeds ---
int16_t current_planetary_speed = 0;
int16_t current_johnson_speed = 0;

// --- Error Loop ---
void error_loop() {
  while (1) {
    digitalWrite(ledb, HIGH);
    delay(100);
    digitalWrite(ledb, LOW);
    delay(100);
  }
}

// --- Callback for /cmd_vel2 ---
void subscription_callback(const void *msgin) {
  const geometry_msgs__msg__Twist *msg = (const geometry_msgs__msg__Twist *)msgin;
  
  // linear.x controls planetary motor (left stick vertical)
  float linear_x = msg->linear.x;
  
  // angular.z controls johnson motor (right stick horizontal, negated)
  float angular_z = msg->angular.z;
  
  // Convert to PWM values (-1.0 to 1.0 range to -255 to 255)
  int16_t planetary_speed = (int16_t)(constrain(linear_x, -1.0, 1.0) * 255);
  int16_t johnson_speed = (int16_t)(constrain(angular_z, -1.0, 1.0) * 255);
  
  control_planetary_motor(planetary_speed);
  control_johnson_motor(johnson_speed);
}

// --- Planetary Motor Control Function ---
void control_planetary_motor(int16_t speed) {
  // Constrain speed to valid range
  speed = constrain(speed, -255, 255);
  current_planetary_speed = speed;

  if (speed >= 0) {
    digitalWrite(dir_planetary, HIGH);
    ledcWrite(0, speed);
  } else {
    digitalWrite(dir_planetary, LOW);
    ledcWrite(0, -speed);
  }

  // Publish PWM array
  pwm_msg.data.data[0] = current_planetary_speed;
  pwm_msg.data.data[1] = current_johnson_speed;
  pwm_msg.data.size = 2;
  RCSOFTCHECK(rcl_publish(&pwm_publisher, &pwm_msg, NULL));
}

// --- Johnson Motor Control Function ---
void control_johnson_motor(int16_t speed) {
  // Constrain speed to valid range
  speed = constrain(speed, -255, 255);
  current_johnson_speed = speed/2;

  if (speed >= 0) {
    digitalWrite(dir_johnson, HIGH);
    ledcWrite(1, speed);
  } else {
    digitalWrite(dir_johnson, LOW);
    ledcWrite(1, -speed);
  }

  // Publish PWM array
  pwm_msg.data.data[0] = current_planetary_speed;
  pwm_msg.data.data[1] = current_johnson_speed;
  pwm_msg.data.size = 2;
  RCSOFTCHECK(rcl_publish(&pwm_publisher, &pwm_msg, NULL));
}

// --- Setup Function ---
void setup() {
  Serial.begin(115200);

  // Pin setup
  pinMode(dir_planetary, OUTPUT);
  pinMode(dir_johnson, OUTPUT);
  pinMode(ledb, OUTPUT);
  digitalWrite(ledb, HIGH);

  // PWM setup for Planetary motor (Channel 0)
  ledcSetup(0, 5000, 8);
  ledcAttachPin(pwm_planetary, 0);
  
  // PWM setup for Johnson motor (Channel 1)
  ledcSetup(1, 5000, 8);
  ledcAttachPin(pwm_johnson, 1);

  // micro-ROS init
  set_microros_transports();
  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "motor_controller", "", &support));

  // --- Subscriber for /cmd_vel2 ---
  RCCHECK(rclc_subscription_init_default(
    &subscriber,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
    "/cmd_vel2"));

  // --- PWM Publisher ---
  RCCHECK(rclc_publisher_init_default(
    &pwm_publisher,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int16MultiArray),
    "/pwm_feedback"));

  // --- Initialize PWM message ---
  pwm_msg.data.data = (int16_t *)malloc(2 * sizeof(int16_t));
  pwm_msg.data.capacity = 2;
  pwm_msg.data.size = 2;
  pwm_msg.data.data[0] = 0;
  pwm_msg.data.data[1] = 0;

  // --- Executor with 1 subscription ---
  RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
  RCCHECK(rclc_executor_add_subscription(&executor, &subscriber, &cmd_msg, &subscription_callback, ON_NEW_DATA));

  digitalWrite(ledb, LOW);  // Turn off LED when setup is complete
}

// --- Loop Function ---
void loop() {
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
}
