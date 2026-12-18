#include <Arduino.h>
#include <Servo.h>
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

// set to false to run without movin servos
#define DRY_RUN false

// servo pins
#define BASE_PIN 9
#define SHOULDER_PIN 10
#define ELBOW_PIN 11
#define GRIPPER_PIN 12

// time constants
#define DEFAULT_MOVE_TIME 1000UL
#define MIN_MOVE_TIME 100UL
#define MAX_MOVE_TIME 10000UL

// math constants
#define RAD2DEG 57.2957795131f
#define DEG2RAD 0.0174532925f

// arm geometry (!! m !!)
#define L0 0.4f
#define L1 0.4f
#define L2 0.4f
#define h_g 0.02f

// serial input buf
#define BUFFER_SIZE 96

#define MIN_PULSE_US 544.0f
#define MAX_PULSE_US 2400.0f

const float SERVO_OFFSET[3] = { 0.0f, 90.0f, 90.0f };   // deg
const float SERVO_DIRECTION[3] = { 1.0f, 1.0f, 1.0f };  // sign
const float SERVO_MIN[3] = { 15.0f, 15.0f, 15.0f };     // deg
const float SERVO_MAX[3] = { 165.0f, 165.0f, 165.0f };  // deg

const float START_ANGLES[3] = { 45.0f, 45.0f, 45.0f };

const float GRIPPER_OPEN = 90.0f;
const float GRIPPER_CLOSE = 20.0f;

Servo base_servo;
Servo shoulder_servo;
Servo elbow_servo;
Servo gripper_servo;

struct Vec3 {
  float x;
  float y;
  float z;
};

struct JointAngles {
  float base;
  float shoulder;
  float elbow;
};

struct IKResult {
  bool valid;
  JointAngles angles;
};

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

int angle_to_us(float angle_deg) {
  float us = MIN_PULSE_US + (angle_deg / 180.0f) * (MAX_PULSE_US - MIN_PULSE_US);
  return roundf(us);
}

float cubic_interp(float q_0, float q_f, float u) {
  return q_0 + (q_f - q_0) * (3.0f * u * u - 2.0f * u * u * u);
}

float clampf(float value, float min, float max) {
  if (value < min)
    return min;
  if (value > max)
    return max;
  return value;
}

float rad(float deg) {
  return deg * DEG2RAD;
}

float deg(float rad) {
  return rad * RAD2DEG;
}

float joint_to_servo(uint8_t joint, float angle) {
  return SERVO_OFFSET[joint] + SERVO_DIRECTION[joint] * deg(angle);
}

float joint_is_valid(uint8_t joint, float angle) {
  float servo_angle = joint_to_servo(joint, angle);

  return isfinite(servo_angle) && servo_angle >= SERVO_MIN[joint] && servo_angle <= SERVO_MAX[joint];
}

bool configuration_is_valid(const JointAngles &q) {
  return joint_is_valid(0, q.base) && joint_is_valid(1, q.shoulder) && joint_is_valid(2, q.elbow);
}

Vec3 calculate_fk(const JointAngles &q) {
  float q0 = q.base;
  float q1 = q.shoulder;
  float q2 = q.elbow;

  float r = L1 * cos(q1) + L2 * cos(q1 + q2);
  float z = L0 + L1 * sin(q1) + L2 * sin(q1 + q2) + h_g;

  Vec3 result;

  result.x = r * cos(q0);
  result.y = r * sin(q0);
  result.z = z;

  return result;
}

IKResult calculate_ik(const Vec3 &p) {
  IKResult result;
  result.valid = false;

  if (!isfinite(p.x) || !isfinite(p.y) || !isfinite(p.z)) {
    return result;
  }

  float q0 = atan2(p.y, p.x);
  float r = sqrt(p.x * p.x + p.y * p.y);
  float z = p.z - L0 - h_g;

  float D = (r * r + z * z - L1 * L1 - L2 * L2) / (2.0f * L1 * L2);

  if (D < -1.000001f || D > 1.000001f) {
    return result;
  }

  D = clampf(D, -1.0f, 1.0f);

  float elbow = acos(D);
  float elbow_solutions[2] = {
    elbow,
    -elbow,
  };

  for (uint8_t i = 0; i < 2; i++) {
    float q2 = elbow_solutions[i];
    float q1 = atan2(z, r) - atan2(L2 * sin(q2), L1 + L2 * cos(q2));

    JointAngles candidate = {
      q0,
      q1,
      q2,
    };

    if (!configuration_is_valid(candidate)) {
      continue;
    }

    result.valid = true;
    result.angles = candidate;

    break;
  }

  return result;
}

void write_servos(const JointAngles &q) {
  if (DRY_RUN) return;

  base_servo.writeMicroseconds(angle_to_us(joint_to_servo(0, q.base)));
  shoulder_servo.writeMicroseconds(angle_to_us(joint_to_servo(1, q.shoulder)));
  elbow_servo.writeMicroseconds(angle_to_us(joint_to_servo(2, q.elbow)));
}

// TODO: b = 2a * sin(phi / 2) - формула расстояния между двумя сторонами клешни по углу
void set_gripper(float value) {
  value = clampf(value, 0.0f, 1.0f);
  float angle = GRIPPER_OPEN + value * (GRIPPER_CLOSE - GRIPPER_OPEN);

  if (!DRY_RUN) {
    gripper_servo.write(roundf(angle));
  }

  Serial.print(F("OK,GRIP"));
  Serial.println(value, 3);
}

void start_motion(const JointAngles &destination, unsigned long duration) {
  if (!configuration_is_valid(destination)) {
    Serial.println(F("ERROR,LIMIT"));
    return;
  }

  if (duration < MIN_MOVE_TIME || duration > MAX_MOVE_TIME) {
    Serial.println(F("ERROR,DURATION"));
    return;
  }

  start_angles = current_angles;
  target_angles = destination;

  motion_start = millis();
  motion_duration = duration;

  moving = true;

  Serial.println(F("OK,MOVING"));
}

void update_motion() {
  if (!moving) {
    return;
  }

  unsigned long elapsed = millis() - motion_start;
  float u = (float)elapsed / (float)motion_duration;

  if (u >= 1.0f) {
    u = 1.0f;
  }

  current_angles.base = cubic_interp(start_angles.base, target_angles.base, u);
  current_angles.shoulder = cubic_interp(start_angles.shoulder, target_angles.shoulder, u);
  current_angles.elbow = cubic_interp(start_angles.elbow, target_angles.elbow, u);

  write_servos(current_angles);

  if (u >= 1.0f) {
    current_angles = target_angles;
    moving = false;

    Serial.println("OK,DONE");
  }
}

void stop_motion() {
  moving = false;
  Serial.println(F("OK,STOPPED"));
}

void print_angles(const JointAngles &q) {
  Serial.print(F("OK,"));
  Serial.print(degrees(q.base), 3);
  Serial.print(',');
  Serial.print(degrees(q.shoulder), 3);
  Serial.print(',');
  Serial.println(degrees(q.elbow), 3);
}

void print_position(const Vec3 &p) {
  Serial.print(F("OK,"));
  Serial.print(p.x, 3);
  Serial.print(',');
  Serial.print(p.y, 3);
  Serial.print(',');
  Serial.println(p.z, 3);
}

void handle_command(char *command) {
  float x, y, z, a, b, c;
  unsigned long duration;

  if (strcmp(command, "PING") == 0) {
    Serial.println(F("OK,PONG"));
    return;
  }

  if (strcmp(command, "STOP") == 0) {
    stop_motion();
    return;
  }

  if (strcmp(command, "STATUS") == 0) {
    Serial.print(F("OK,"));
    Serial.print(moving ? F("MOVING") : F("IDLE"));
    Serial.print(',');
    print_angles(current_angles);
    return;
  }

  // IK x y z
  if (strncmp(command, "IK ", 3) == 0) {
    char sx[16], sy[16], sz[16];
    if (sscanf(command + 3, "%15s %15s %15s", sx, sy, sz) == 3) {
      x = atof(sx);
      y = atof(sy);
      z = atof(sz);

      Serial.println(x);
      Serial.println(y);
      Serial.println(z);

      IKResult result = calculate_ik({ x, y, z });
      if (!result.valid) {
        Serial.println(F("ERROR,UNREACHABLE"));
        return;
      }
      print_angles(result.angles);
      return;
    }
  }

  // FK a b c
  if (strncmp(command, "FK ", 3) == 0) {
    char sa[16], sb[16], sc[16];
    if (sscanf(command + 3, "%15s %15s %15s", sa, sb, sc) == 3) {
      JointAngles q = { radians(atof(sa)), radians(atof(sb)), radians(atof(sc)) };
      print_position(calculate_fk(q));
      return;
    }
  }

  // MOVE x y z [duration]
  if (strncmp(command, "MOVE ", 5) == 0) {
    char sx[16], sy[16], sz[16], sd[16];
    int n = sscanf(command + 5, "%15s %15s %15s %15s", sx, sy, sz, sd);
    if (n >= 3) {
      target_position = { atof(sx), atof(sy), atof(sz) };
      duration = (n == 4) ? strtoul(sd, NULL, 10) : DEFAULT_MOVE_TIME;
      IKResult result = calculate_ik(target_position);
      if (!result.valid) {
        Serial.println(F("ERROR,UNREACHABLE"));
        return;
      }
      start_motion(result.angles, duration);
      return;
    }
  }

  // JOINT a b c [duration]
  if (strncmp(command, "JOINT ", 6) == 0) {
    char sa[16], sb[16], sc[16], sd[16];
    int n = sscanf(command + 6, "%15s %15s %15s %15s", sa, sb, sc, sd);
    if (n >= 3) {
      JointAngles q = { radians(atof(sa)), radians(atof(sb)), radians(atof(sc)) };
      duration = (n == 4) ? strtoul(sd, NULL, 10) : DEFAULT_MOVE_TIME;
      start_motion(q, duration);
      return;
    }
  }

  // GRIP value
  if (strncmp(command, "GRIP ", 5) == 0) {
    char sv[16];
    if (sscanf(command + 5, "%15s", sv) == 1) {
      set_gripper(atof(sv));
      return;
    }
  }

  Serial.println(F("ERROR,UNKNOWN_COMMAND"));
}

void read_serial() {
  while (Serial.available()) {
    char c = Serial.read();

    if (c == '\n') {
      input_buffer[input_length] = '\0';

      if (input_length > 0) {
        handle_command(input_buffer);
      }

      input_length = 0;
    } else if (c != '\r') {
      if (input_length < BUFFER_SIZE - 1) {
        input_buffer[input_length++] = c;
      } else {
        input_length = 0;
        Serial.println(F("ERROR,BUFFER_OVERFLOW"));
      }
    }
  }
}

void setup() {
  Serial.begin(115200);

  if (!DRY_RUN) {
    base_servo.attach(BASE_PIN);
    shoulder_servo.attach(SHOULDER_PIN);
    elbow_servo.attach(ELBOW_PIN);
    gripper_servo.attach(GRIPPER_PIN);

    write_servos(current_angles);
    gripper_servo.write(GRIPPER_OPEN);
  }
}

void loop() {
  read_serial();
  update_motion();
}
