#ifndef LINEROBOT_STEERING_H
#define LINEROBOT_STEERING_H

typedef void (*setMotorSpeedFunction)(int speed);
typedef void (*displayMessageFunction)(String line1, String line2);
typedef void (*setLEDFunction)(bool state);

// Set this to a value that works for you - 400 is generally a good starting point
#define INFRARED_THRESHOLD 400  // The threshold value for the IR sensors - the value that the (baseline adjusted) value of the IR sensor must be above to be considered triggered

// Set to true if you want to enable a more verbose level of logging from the base code
#define DEBUG false

// Want your to connect to the WiFi network? Set these to the WiFi SSID and password (leave them blank to not connect to WiFi)
#define WIFI_SSID ""
#define WIFI_PASSWORD ""

/**
 * This is the steering function for the line-following robot.
 * 
 * It will be called repeatedly about 500 times per second, and it is here where you will implement your robot driving logic.
 * 
 * We've provided a very simple starting point to get you started, but this is not going to get your robot around the track, 
 * so you will need to replace this with your own logic to steer your robot around the track.
 * 
 * Don't forget to read the README.md file for information on getting started with your robot, and for tips on how to implement your steering logic.
 * 
 * Good luck, and have fun!
 */
void steerRobot(bool inner_left_triggered, bool inner_right_triggered, bool outer_left_triggered, bool outer_right_triggered,       // Boolean values indicating whether each sensor is triggered (true == over the line, false == not over the line)
                int inner_left_value,       int inner_right_value,      int outer_left_value,      int outer_right_value,           // Values from each of the IR sensors (Will generally be in the range -100 -> 1000 (where higher values mean more over the line)
                int current_speed_left, int current_speed_right,                                                                    // Current speed of the left and right motors (between -255 and +255)
                setMotorSpeedFunction setMotorSpeedLeft, setMotorSpeedFunction setMotorSpeedRight,                                  // Functions to set the speed of the left and right motors  
                displayMessageFunction displayMessage,                                                                              // Function to display a message on the OLED display
                setLEDFunction setLED,                                                                                              // Function to control a single LED on the front left of the robot board (can be useful to provide a quick visual indication of a certain status)
                LineRobotBoard* board                                                                                               // Pointer to the LineRobotBoard object, if you wish to directly access or control the board capabilities
            ) {

  // Base forward speed and controller gain (tune these on your track)
  const int base_speed = 220;            // nominal forward speed
  const float Kp = 0.5f;                 // proportional gain for steering

  // Compute a lateral error from sensor values.
  // Positive error -> line is more on the right, so turn right (slow right, speed up left)
  // Negative error -> line more on the left, so turn left.
  int inner_balance = inner_right_value - inner_left_value;   // inner sensors dominate for tight following
  int outer_balance = outer_right_value - outer_left_value;   // outer sensors assist on wider curves

  // Weight inner more than outer; adjust weights as needed
  float error = (0.7f * inner_balance) + (0.3f * outer_balance);

  // Recovery biases when only one inner sensor is triggered
  if (inner_left_triggered && !inner_right_triggered) {
    error -= 150;  // nudge to the left
  } else if (inner_right_triggered && !inner_left_triggered) {
    error += 150;  // nudge to the right
  }

  // Reduce base on strong outer triggers (likely sharper curve)
  int adjusted_base = base_speed;
  if (outer_left_triggered || outer_right_triggered) {
    adjusted_base = base_speed - 40; // slow down slightly on curves
  }

  // Proportional steering term
  float turn = Kp * error;

  // Target speeds before clamping
  int target_speed_left  = (int)(adjusted_base - turn);
  int target_speed_right = (int)(adjusted_base + turn);

  // Ensure minimum forward speed when on the line to avoid stalling
  if ((inner_left_triggered || inner_right_triggered) || (outer_left_triggered || outer_right_triggered)) {
    const int min_speed = 120;
    if (target_speed_left < min_speed)  target_speed_left = min_speed;
    if (target_speed_right < min_speed) target_speed_right = min_speed;
  }

  // Clamp to motor limits
  auto clamp = [](int v) {
    if (v > 255) return 255;
    if (v < -255) return -255;
    return v;
  };
  target_speed_left  = clamp(target_speed_left);
  target_speed_right = clamp(target_speed_right);

  // Rate limit changes vs current speeds to reduce jerk
  const int max_delta = 20; // max change per cycle
  int delta_left  = target_speed_left  - current_speed_left;
  int delta_right = target_speed_right - current_speed_right;
  if (delta_left > max_delta)   target_speed_left  = current_speed_left + max_delta;
  if (delta_left < -max_delta)  target_speed_left  = current_speed_left - max_delta;
  if (delta_right > max_delta)  target_speed_right = current_speed_right + max_delta;
  if (delta_right < -max_delta) target_speed_right = current_speed_right - max_delta;

  // Optional debug feedback
  if (DEBUG && displayMessage) {
    displayMessage(String("err:") + String((int)error), String("L:") + String(target_speed_left) + String(" R:") + String(target_speed_right));
  }
  if (setLED) {
    // LED on when we believe we're on/near the line
    bool on_line = inner_left_triggered || inner_right_triggered || outer_left_triggered || outer_right_triggered;
    setLED(on_line);
  }

  // Apply motor speeds
  setMotorSpeedLeft(target_speed_left);
  setMotorSpeedRight(target_speed_right);
}

#endif  // LINEROBOT_STEERING_H
