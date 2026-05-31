#define MOTOR_A_PWM 18
#define MOTOR_A_IN1 19
#define MOTOR_A_IN2 21
#define MOTOR_B_PWM 5
#define MOTOR_B_IN1 17
#define MOTOR_B_IN2 16
#define STBY 4

#define ENC_A_C1 33  // Left Motor Encoder A
#define ENC_A_C2 32  // Left Motor Encoder B
#define ENC_B_C1 26  // Right Motor Encoder A
#define ENC_B_C2 25  // Right Motor Encoder B

#define TRIG_FRONT 13
#define ECHO_FRONT 12
#define TRIG_LEFT 22
#define ECHO_LEFT 23
#define TRIG_RIGHT 14
#define ECHO_RIGHT 27

volatile long left_count = 0, right_count = 0;
const int encoder_ticks_per_revolution = 500;  
const int turn_ticks = encoder_ticks_per_revolution / 4;  
const int uturn_ticks = encoder_ticks_per_revolution / 2; 
const int collision_threshold = 5;  // Minimum distance to detect collision (cm)

void IRAM_ATTR leftEncoder() { left_count++; }
void IRAM_ATTR rightEncoder() { right_count++; }

void setup() {
    Serial.begin(115200);
    
    pinMode(MOTOR_A_PWM, OUTPUT);
    pinMode(MOTOR_A_IN1, OUTPUT);
    pinMode(MOTOR_A_IN2, OUTPUT);
    pinMode(MOTOR_B_PWM, OUTPUT);
    pinMode(MOTOR_B_IN1, OUTPUT);
    pinMode(MOTOR_B_IN2, OUTPUT);
    pinMode(STBY, OUTPUT);
    digitalWrite(STBY, HIGH);

    pinMode(ENC_A_C1, INPUT_PULLUP);
    pinMode(ENC_A_C2, INPUT_PULLUP);
    pinMode(ENC_B_C1, INPUT_PULLUP);
    pinMode(ENC_B_C2, INPUT_PULLUP);

    attachInterrupt(digitalPinToInterrupt(ENC_A_C1), leftEncoder, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC_B_C1), rightEncoder, RISING);

    pinMode(TRIG_FRONT, OUTPUT);
    pinMode(ECHO_FRONT, INPUT);
    pinMode(TRIG_LEFT, OUTPUT);
    pinMode(ECHO_LEFT, INPUT);
    pinMode(TRIG_RIGHT, OUTPUT);
    pinMode(ECHO_RIGHT, INPUT);
}

// Get distance from ultrasonic sensor
long getDistance(int trigPin, int echoPin) {
    digitalWrite(trigPin, LOW);
    delayMicroseconds(2);
    digitalWrite(trigPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(trigPin, LOW);
    
    long duration = pulseIn(echoPin, HIGH, 20000);
    return (duration == 0) ? 999 : (duration * 0.034 / 2);
}

// Move Forward
void moveForward(int speed) {
    analogWrite(MOTOR_A_PWM, speed);
    analogWrite(MOTOR_B_PWM, speed);
    digitalWrite(MOTOR_A_IN1, HIGH);
    digitalWrite(MOTOR_A_IN2, LOW);
    digitalWrite(MOTOR_B_IN1, HIGH);
    digitalWrite(MOTOR_B_IN2, LOW);
}

// Move Backward slightly to avoid collisions
void moveBackward() {
    analogWrite(MOTOR_A_PWM, 150);
    analogWrite(MOTOR_B_PWM, 150);
    digitalWrite(MOTOR_A_IN1, LOW);
    digitalWrite(MOTOR_A_IN2, HIGH);
    digitalWrite(MOTOR_B_IN1, LOW);
    digitalWrite(MOTOR_B_IN2, HIGH);
    delay(200);  // Short reverse delay
    stopMotors();
}

// Stop Motors
void stopMotors() {
    analogWrite(MOTOR_A_PWM, 0);
    analogWrite(MOTOR_B_PWM, 0);
    digitalWrite(MOTOR_A_IN1, LOW);
    digitalWrite(MOTOR_A_IN2, LOW);
    digitalWrite(MOTOR_B_IN1, LOW);
    digitalWrite(MOTOR_B_IN2, LOW);
}

// Turn Left 90 Degrees
void turnLeft() {
    left_count = 0;
    right_count = 0;

    while (right_count < turn_ticks) {
        analogWrite(MOTOR_A_PWM, 150);
        analogWrite(MOTOR_B_PWM, 150);
        digitalWrite(MOTOR_A_IN1, LOW);
        digitalWrite(MOTOR_A_IN2, HIGH);
        digitalWrite(MOTOR_B_IN1, HIGH);
        digitalWrite(MOTOR_B_IN2, LOW);
    }
    stopMotors();
    delay(200);
}

// Turn Right 90 Degrees with Collision Check
void turnRight() {
    left_count = 0;
    right_count = 0;

    while (left_count < turn_ticks) {
        analogWrite(MOTOR_A_PWM, 150);
        analogWrite(MOTOR_B_PWM, 150);
        digitalWrite(MOTOR_A_IN1, HIGH);
        digitalWrite(MOTOR_A_IN2, LOW);
        digitalWrite(MOTOR_B_IN1, LOW);
        digitalWrite(MOTOR_B_IN2, HIGH);
    }
    stopMotors();
    delay(200);

    if (getDistance(TRIG_FRONT, ECHO_FRONT) <= collision_threshold) {
        Serial.println("Obstacle detected after right turn, making another adjustment!");
        moveBackward();
        delay(200);
        turnRight();  // Turn again if still blocked
    }
}

// U-turn with Collision Handling
void uTurn() {
    left_count = 0;
    right_count = 0;

    while (left_count < uturn_ticks) {
        analogWrite(MOTOR_A_PWM, 150);
        analogWrite(MOTOR_B_PWM, 150);
        digitalWrite(MOTOR_A_IN1, LOW);
        digitalWrite(MOTOR_A_IN2, HIGH);
        digitalWrite(MOTOR_B_IN1, LOW);
        digitalWrite(MOTOR_B_IN2, HIGH);
    }
    stopMotors();
    delay(200);

    if (getDistance(TRIG_FRONT, ECHO_FRONT) <= collision_threshold) {
        Serial.println("Collision detected after U-turn! Rotating another 90° left.");
        moveBackward();
        delay(200);
        turnLeft();
    }
}

// Maze-Solving Algorithm (Flutter)
void loop() {
    long frontDist = getDistance(TRIG_FRONT, ECHO_FRONT);
    long leftDist = getDistance(TRIG_LEFT, ECHO_LEFT);
    long rightDist = getDistance(TRIG_RIGHT, ECHO_RIGHT);

    Serial.print("Front: "); Serial.print(frontDist);
    Serial.print(" Left: "); Serial.print(leftDist);
    Serial.print(" Right: "); Serial.println(rightDist);

    if (frontDist > 4) {
        moveForward(200);
    } 
    else {
        stopMotors();
        delay(500);

        if (leftDist > 4) {
            turnLeft();
        } 
        else if (rightDist > 4) {
            turnRight();
        } 
        else {
            uTurn();
        }
    }
}