#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rcl/error_handling.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/twist.h>
#include <Arduino.h>
//triangle cyclioidal 30 rpm
//circle wormgear
//x gripper
//square base
// ---------------- Pin Definitions ----------------
// Motors: [gripper, bevel_left, bevel_right, elbow, shoulder, base]
const int pwmPins[6] = {17, 32, 12, 18, 25, 22};  // PWM pins for 6 motors
const int dirPins[6] = {5, 33, 13, 19, 26, 23};  // Direction pins for 6 motors
const int ledPin = 36;                             // Error LED

// ---------------- ROS2 Structures ----------------
rcl_subscription_t subscriber;
rcl_publisher_t pwm_feedback_publisher;
rclc_executor_t executor;
rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;
geometry_msgs__msg__Twist cmd_msg;

// ---------------- Macros ----------------
#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){error_loop();}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){}}

// ---------------- Function Declarations ----------------
void subscription_callback(const void *msgin);
void control_motors(const geometry_msgs__msg__Twist *msg);
void control_bevel_differential(float linear_actuator, float angular_wrist);
void control_single_motor(int motor_idx, float value);
void error_loop();

// ---------------- Error LED Blink ----------------
void error_loop() {
  while (1) {
    digitalWrite(ledPin, HIGH);
    delay(100);
    digitalWrite(ledPin, LOW);
    delay(100);
  }
}

// ---------------- Callback for /cmd_vel2 ----------------
void subscription_callback(const void *msgin) {
  const geometry_msgs__msg__Twist *msg = (const geometry_msgs__msg__Twist *)msgin;
  control_motors(msg);
}

// ---------------- Control Motors Based on Button State ----------------
void control_motors(const geometry_msgs__msg__Twist *msg) {
  // Check if any button is "pressed" by checking if linear.y, linear.z, angular.x, or angular.y are non-zero
  // (These correspond to buttons in the joy2 callback logic)
  bool button_pressed = (msg->linear.y != 0.0) || (msg->linear.z != 0.0) || 
                        (msg->angular.x != 0.0) || (msg->angular.y != 0.0);

  if (!button_pressed) {
    // No button pressed: control bevel gear mechanism (wrist + actuator)
    // linear.x = actuator motion (up/down)
    // angular.z = wrist rotation
    control_bevel_differential(msg->linear.x, msg->angular.z);
    
    // Stop other motors
    control_single_motor(0, 0.0);  // gripper
    control_single_motor(3, 0.0);  // elbow
    control_planetary_motor(4, 0.0);  // shoulder
    control_planetary_motor(5, 0.0);  // base
  } else {
    // Button pressed: control individual joints
    // Stop bevel mechanism
    control_single_motor(1, 0.0);  // bevel_left
    control_single_motor(2, 0.0);  // bevel_right
    
    // Control other joints based on which value is non-zero
    control_single_motor(0, msg->linear.y);   // gripper (button[0] - cross)
    control_single_motor(3, msg->linear.z);   // elbow (button[1] - circle)
    control_planetary_motor(4, msg->angular.x);  // shoulder (button[2] - triangle)
    control_planetary_motor(5, msg->angular.y);  // base (button[3] - square)
  }

  // --- Publish feedback at limited rate ---
  static unsigned long last_pub_time = 0;
  unsigned long now = millis();

  if (now - last_pub_time >= 50) { // 20Hz feedback rate
    last_pub_time = now;

    geometry_msgs__msg__Twist feedback;
    feedback.linear.x  = msg->linear.x;
    feedback.linear.y  = msg->linear.y;
    feedback.linear.z  = msg->linear.z;
    feedback.angular.x = msg->angular.x;
    feedback.angular.y = msg->angular.y;
    feedback.angular.z = msg->angular.z;

    RCSOFTCHECK(rcl_publish(&pwm_feedback_publisher, &feedback, NULL));
  }
}

// ---------------- Bevel Gear Differential Control ----------------
void control_bevel_differential(float linear_actuator, float angular_wrist) {
  // Differential drive logic for bevel gear mechanism
  // linear_actuator: both motors same direction → gripper up/down
  // angular_wrist: motors opposite direction → wrist rotation
  
  float left_speed = constrain(linear_actuator - angular_wrist, -1.0, 1.0);
  float right_speed = constrain(linear_actuator + angular_wrist, -1.0, 1.0);
  
  // Left motor (index 1)
  int left_pwm = abs(left_speed * 255);
  digitalWrite(dirPins[1], (left_speed >= 0) ? HIGH : LOW);
  ledcWrite(1, left_pwm);
  
  // Right motor (index 2)
  int right_pwm = abs(right_speed * 255);
  digitalWrite(dirPins[2], (right_speed >= 0) ? HIGH : LOW);
  ledcWrite(2, right_pwm);
}

// ---------------- Control Single Motor ----------------
void control_single_motor(int motor_idx, float value) {
  float val = constrain(value, -1.0, 1.0);
  int pwm_val = abs(val * 255);
  
  digitalWrite(dirPins[motor_idx], (val >= 0) ? HIGH : LOW);
  ledcWrite(motor_idx, pwm_val);
}

void control_planetary_motor(int motor_idx, float value) {
  float val = constrain(value, -1.0, 1.0);
  int pwm_val = abs(val * 255) / 4;
  
  digitalWrite(dirPins[motor_idx], (val >= 0) ? HIGH : LOW);
  ledcWrite(motor_idx, pwm_val);
}

// ---------------- Setup ----------------
void setup() {
  Serial.begin(115200);
  delay(2000);

  // Setup motor control pins
  for (int i = 0; i < 6; i++) {
    pinMode(dirPins[i], OUTPUT);
    ledcSetup(i, 5000, 8); // channel i, 5kHz, 8-bit resolution
    ledcAttachPin(pwmPins[i], i);
  }

  pinMode(ledPin, OUTPUT);
  digitalWrite(ledPin, HIGH);

  // --- micro-ROS init ---
  set_microros_transports();
  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "Arm", "", &support));

  // --- Subscriber: /cmd_vel2 ---
  RCCHECK(rclc_subscription_init_default(
    &subscriber,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
    "/cmd_vel2"
  ));

  // --- Publisher: /pwm_feedback2 ---
  RCCHECK(rclc_publisher_init_default(
    &pwm_feedback_publisher,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
    "/pwm_feedback2"
  ));

  // --- Executor setup ---
  RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
  RCCHECK(rclc_executor_add_subscription(
    &executor, &subscriber, &cmd_msg, &subscription_callback, ON_NEW_DATA
  ));

  Serial.println("micro-ROS Motor Controller Node started");
  digitalWrite(ledPin, LOW);
}

// ---------------- Loop ----------------
void loop() {
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
}