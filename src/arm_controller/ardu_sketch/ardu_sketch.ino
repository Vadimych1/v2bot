#include <Arduino.h>
#include <Servo.h>
#include <math.h>
#include <string.h>
#include <stdio.h>

// set to false to run without movin servos
#define DRY_RUN true

// servo pins
#define BASE_PIN 0
#define SHOULDER_PIN 0
#define ELBOW_PIN 0
#define GRIPPER_PIN 0

// time constants
#define DEFAULT_MOVE_TIME 1000UL
#define MIN_MOVE_TIME 100UL
#define MAX_MOVE_TIME 10000UL

// math constants
#define RAD2DEG 57.2957795131f
#define DEG2RAD 0.0174532925f

// arm geometry (!! mm !!)
#define L0 0.0f
#define L1 0.0f
#define L2 0.0f
#define h_g 0.0f

// serial input buf
#define BUFFER_SIZE 96

const float SERVO_OFFSET[3] = {90.0f, 90.0f, 90.0f}; // deg
const float SERVO_DIRECTION[3] = {1.0f, 1.0f, 1.0f}; // sign
const float SERVO_MIN[3] = {0.0f, 15.0f, 15.0f};     // deg
const float SERVO_MAX[3] = {180.0f, 165.0f, 165.0f}; // deg

const float START_ANGLES[3] = {0.0f, 45.0f, -90.0f};

const float GRIPPER_OPEN = 90.0f;
const float GRIPPER_CLOSE = 20.0f;

Servo base_servo;
Servo shoulder_servo;
Servo elbow_servo;
Servo gripper_servo;

struct Vec3
{
    float x;
    float y;
    float z;
}

struct JointAngles
{
    float base;
    float shoulder;
    float elbow;
}

struct IKResult
{
    bool valid;
    JointAngles angles;
}

Vec3 target_position;
JointAngles current_angles = {
    START_ANGLES[0] * DEG2RAD,
    START_ANGLES[1] * DEG2RAD,
    START_ANGLES[2] * DEG2RAD,
};

JointAngles start_angles;
JointAngles target_angles;

bool moving = false;

unsigned long motion_start = 0;
unsigned long motion_duration = DEFAULT_MOVE_TIME;

char input_buffer[BUFFER_SIZE];
uint8_t input_length = 0;

float cubic_interp(float q_0, float q_f, float u)
{
    return q_0 + (q_f - q_0) * (3.0f * u * u - 2.0f * u * u * u);
}

float clampf(float value, float min, float max)
{
    if (value < min)
        return min;
    if (value > max)
        return max;
    return value;
}

float rad(float deg)
{
    return deg * DEG2RAD;
}

float deg(float rad)
{
    return rad * RAD2DEG;
}

float joint_to_servo(uint8_t joint, float angle)
{
    return SERVO_OFFSET[joint] + SERVO_DIRECTION[joint] * deg(angle);
}

float joint_is_valid(uint8_t joint, float angle)
{
    float servo_angle = joint_to_servo(joint, angle);

    return isfinite(servo_angle) &&
           servo_angle >= SERVO_MIN[joint] &&
           servo_angle <= SERVO_MAX[joint];
}

bool configuration_is_valid(const JointAngles &q)
{
    return joint_is_valid(0, q.base) &&
           joint_is_valid(1, q.shoulder) &&
           joint_is_valid(2, q.elbow);
}

void setup()
{
}

void loop() {}

void calculate_ik() {}
