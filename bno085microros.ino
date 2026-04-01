/* MICRO-ROS PUBLISHER FOR BNO085 COMPASS
   - Tilt compensated
   - Magnetometer enforced
   - Circular Low Pass Filter (LPF)
   - Float32 heading output
*/

#include <micro_ros_arduino.h>

#include <Wire.h>
#include <Adafruit_BNO08x.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <std_msgs/msg/float32.h>
#include <math.h>

/* ---------------- BNO085 ---------------- */
Adafruit_BNO08x bno08x;
sh2_SensorValue_t sensorValue;

/* Surat magnetic declination (update yearly if needed) */
#define MAG_DECLINATION_DEG 0.6

/* ---------------- micro-ROS ---------------- */
rcl_publisher_t publisher;
std_msgs__msg__Float32 heading_msg;

rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t timer;

#define LED_PIN 2

#define RCCHECK(fn) { rcl_ret_t rc = fn; if (rc != RCL_RET_OK) error_loop(); }
#define RCSOFTCHECK(fn) { rcl_ret_t rc = fn; if (rc != RCL_RET_OK) {} }

/* ---------------- Error loop ---------------- */
void error_loop()
{
  while (1) {
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
    delay(100);
  }
}

/* ---------------- LPF ---------------- */
float lpf_alpha = 0.9;        // Higher = smoother
float prev_heading = 0.0;
bool filter_initialized = false;

/* ---------------- Timer Callback ---------------- */
void timer_callback(rcl_timer_t * timer, int64_t last_call_time)
{
  RCLC_UNUSED(last_call_time);
  if (timer == NULL) return;

  if (!bno08x.getSensorEvent(&sensorValue)) return;

  if (sensorValue.sensorId != SH2_ROTATION_VECTOR) return;

  /* Quaternion from BNO085 */
  float qw = sensorValue.un.rotationVector.real;
  float qx = sensorValue.un.rotationVector.i;
  float qy = sensorValue.un.rotationVector.j;
  float qz = sensorValue.un.rotationVector.k;

  /* Quaternion → yaw (CCW mathematical yaw) */
  float yaw = atan2(
    2.0f * (qw * qz + qx * qy),
    1.0f - 2.0f * (qy * qy + qz * qz)
  );

  float yawDeg = yaw * RAD_TO_DEG;
  if (yawDeg < 0) yawDeg += 360.0;

  /* Convert to compass CW heading */
  float current_heading = 360.0 - yawDeg;

  /* Magnetic declination correction */
  current_heading += MAG_DECLINATION_DEG;
  if (current_heading >= 360.0) current_heading -= 360.0;
  if (current_heading < 0) current_heading += 360.0;

  /* -------- Circular Low Pass Filter -------- */
  float filtered_heading;

  if (!filter_initialized) {
    filtered_heading = current_heading;
    filter_initialized = true;
  } else {
    float prev_rad = prev_heading * DEG_TO_RAD;
    float curr_rad = current_heading * DEG_TO_RAD;

    float x = lpf_alpha * cos(prev_rad) +
              (1.0 - lpf_alpha) * cos(curr_rad);
    float y = lpf_alpha * sin(prev_rad) +
              (1.0 - lpf_alpha) * sin(curr_rad);

    filtered_heading = atan2(y, x) * RAD_TO_DEG;
    if (filtered_heading < 0) filtered_heading += 360.0;
  }

  prev_heading = filtered_heading;

  heading_msg.data = filtered_heading;
  RCSOFTCHECK(rcl_publish(&publisher, &heading_msg, NULL));
}

/* ---------------- Setup ---------------- */
void setup()
{
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);

  Serial.begin(115200);
  Wire.begin();

  if (!bno08x.begin_I2C()) {
    Serial.println("❌ BNO085 not detected!");
    error_loop();
  }

  /* Force magnetometer + fusion */
  bno08x.enableReport(SH2_MAGNETIC_FIELD_CALIBRATED, 5000);
  bno08x.enableReport(SH2_ROTATION_VECTOR, 5000);   // Uses mag + accel + gyro

  set_microros_transports();
  delay(2000);

  allocator = rcl_get_default_allocator();

  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "bno085_heading_node", "", &support));

  RCCHECK(rclc_publisher_init_default(
    &publisher,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
    "/imu_data"));

  RCCHECK(rclc_timer_init_default(
    &timer,
    &support,
    RCL_MS_TO_NS(50),   // 20 Hz
    timer_callback));

  RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
  RCCHECK(rclc_executor_add_timer(&executor, &timer));
}

/* ---------------- Loop ---------------- */
void loop()
{
  RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100)));
}
