#include <AFMotor.h>

// Creating objects for the motors
AF_DCMotor motor1(1);
AF_DCMotor motor2(2);
AF_DCMotor motor3(3);
AF_DCMotor motor4(4);

#define Speed_turning 118

// Default driving speed
int Speed = 180;   

// Left side ultrasonic sensor pins
const int L1Trig = 48;
const int L1Echo = 49;

// Right side ultrasonic sensor pins
const int R2Trig = 52;
const int R2Echo = 53;

//Side-stop RED LEDs
const int LED_PINS[4] = {40, 41, 42, 43}; 

// GPIO connections from Raspberry Pi
int leftPin = 32;
int rightPin = 33;
int forwardPin = 34;
int backwardPin = 23;

//Raspberry Pi (BCM18) used to control motor speed
const int speedPwmPin = 25;  

void setup() {
    Serial.begin(9600);  // Initialize serial communication for debugging and distance monitoring

   // Configure Raspberry Pi command pins as inputs
    pinMode(leftPin, INPUT);
    pinMode(rightPin, INPUT);
    pinMode(forwardPin, INPUT);
    pinMode(backwardPin, INPUT);

   // Set initial speed for all motors
    motor1.setSpeed(Speed);
    motor2.setSpeed(Speed);
    motor3.setSpeed(Speed);
    motor4.setSpeed(Speed);

   // Configure ultrasonic sensor pins
    pinMode(L1Trig, OUTPUT);
    pinMode(R2Trig, OUTPUT);
    pinMode(L1Echo, INPUT);
    pinMode(R2Echo, INPUT);

   // Configure PWM input pin
    pinMode(speedPwmPin, INPUT);

   // Initialize side-stop LEDs and turn them OFF
    for (int i = 0; i < 4; i++) 
    {
       pinMode(LED_PINS[i], OUTPUT);
       digitalWrite(LED_PINS[i], LOW);
    }
}

// Turn all side-stop LEDs ON or OFF
void setSideStopLEDs(bool on)
{
   for (int i = 0; i < 4; i++)
     {
      digitalWrite(LED_PINS[i], on ? HIGH : LOW);
     }
}

void loop() {
  
    // Read PWM signal from Raspberry Pi and convert it to motor speed (0–255)
    unsigned long highTime = pulseIn(speedPwmPin, HIGH, 25000);
    unsigned long lowTime  = pulseIn(speedPwmPin, LOW,  25000);
    unsigned long period   = highTime + lowTime;

    // Calculate duty cycle and update speed only if a valid PWM signal is detected
    if (period > 0) {
        float duty = (float)highTime / (float)period;  
        int newSpeed = (int)(duty * 255.0);

        // Update speed only if the change is significant to avoid jitter
        if (abs(newSpeed - Speed) > 2) {
            Speed = newSpeed;
        }
    }
    // Read distance from left ultrasonic sensor (in centimeters)
    int leftSensor = sensorOne();
    delayMicroseconds(10);
    Serial.print("Left Sensor: "); 
    Serial.println(leftSensor);

    // Read distance from right ultrasonic sensor (in centimeters)
    int rightSensor = sensorTwo(); 
    delayMicroseconds(10);  
    Serial.print("Right Sensor: ");
    Serial.println(rightSensor);
    
   // If the Raspberry Pi requests backward motion, execute it immediately
    if (digitalRead(backwardPin) == HIGH) {
        setSideStopLEDs(false);
        backward();
    }
    
    // If a side obstacle is detected within the safety threshold, stop the robot
    else if (rightSensor < 25 || leftSensor < 25) {
        setSideStopLEDs(true);
        Stop();  // Stop if an obstacle is detected locally
    }

    // Otherwise, execute movement commands from Raspberry Pi
    else {
        if (digitalRead(rightPin) == HIGH) {
            setSideStopLEDs(false); 
            right();
        } 
        else if (digitalRead(leftPin) == HIGH) {
            setSideStopLEDs(false);
            left();
        }
        else if (digitalRead(forwardPin) == HIGH) {
            setSideStopLEDs(false);
            forward();
        }
        else {
            setSideStopLEDs(false);
            Stop();  
        }
    }
}

int sensorOne() {
  // Trigger ultrasonic pulse on left sensor
    digitalWrite(L1Trig, LOW);
    delayMicroseconds(2);
    digitalWrite(L1Trig, HIGH);
    delayMicroseconds(10);
    digitalWrite(L1Trig, LOW);
    
    // Measure echo pulse duration (timeout after 50 ms)
    long duration = pulseIn(L1Echo, HIGH, 50000); 

    // Convert time to distance in centimeters
    int distance = duration / 29 / 2;

    // Return a safe default distance if no echo is received
    if(distance == 0)
       return 30;
    else
       return distance;
}

int sensorTwo() {
    // Trigger ultrasonic pulse on right sensor
    digitalWrite(R2Trig, LOW);
    delayMicroseconds(2);
    digitalWrite(R2Trig, HIGH);
    delayMicroseconds(10);
    digitalWrite(R2Trig, LOW);

    // Measure echo pulse duration (timeout after 50 ms)
    long duration = pulseIn(R2Echo, HIGH, 50000);
    
     // Convert time to distance in centimeters
    int distance = duration / 29 / 2;

    // Return a safe default distance if no echo is received
    if(distance == 0) 
        return 30;
    else 
        return distance;
}

void forward() {
    // Set current speed for all motors
    motor1.setSpeed(Speed);
    motor2.setSpeed(Speed);
    motor3.setSpeed(Speed);
    motor4.setSpeed(Speed);

    // Drive all motors forward
    motor1.run(FORWARD);
    motor2.run(FORWARD);
    motor3.run(FORWARD);
    motor4.run(FORWARD);
}

void left() {
    // Use reduced speed for smoother turning
    motor1.setSpeed(Speed_turning);
    motor2.setSpeed(Speed_turning);
    motor3.setSpeed(Speed_turning);
    motor4.setSpeed(Speed_turning);

    // Rotate robot left (left side forward, right side backward)
    motor1.run(FORWARD);
    motor2.run(BACKWARD);
    motor3.run(BACKWARD);
    motor4.run(FORWARD);
}

void right() {
    // Use reduced speed for smoother turning
    motor1.setSpeed(Speed_turning);
    motor2.setSpeed(Speed_turning);
    motor3.setSpeed(Speed_turning);
    motor4.setSpeed(Speed_turning);

    // Rotate robot right (left side backward, right side forward)
    motor1.run(BACKWARD);
    motor2.run(FORWARD);
    motor3.run(FORWARD);
    motor4.run(BACKWARD);
}

void backward() {
    // Drive all motors backward using the last configured speed
    motor1.run(BACKWARD);
    motor2.run(BACKWARD);
    motor3.run(BACKWARD);
    motor4.run(BACKWARD);
}

void Stop() {
    // Stop all motors by releasing them
    motor1.run(RELEASE);
    motor2.run(RELEASE);
    motor3.run(RELEASE);
    motor4.run(RELEASE);
}
