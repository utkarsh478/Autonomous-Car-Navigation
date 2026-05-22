//#define USE_PID    // <--- TOGGLE THIS LINE

#include <Arduino.h>
#include "MotorDriver.h"
#include "Encoder.h"
#include "IMU.h"
#include "Navigator.h"

#ifdef USE_PID
  #include "PID.h"
#else
  #include "MRAC.h"
  #include "Disturbance.h"
#endif

MotorDriver motor(9,8,10,7,6,5);
Encoder encoder(3,2,6.8,28); // Connected to left wheel
IMU imu;

// Set your desired target coordinate here (X, Y)
Navigator nav(2,1); 

// ----------------------------------
// Controllers
// ----------------------------------

#ifdef USE_PID

  // --- PID MODE ---
  PID anglePID(
      2.0,    // Kp
      0.05,   // Ki
      0.4,    // Kd
      95,     // pwmLimit
      200     // integral limit (anti-windup)
  );

  PID distPID(
      3.0,    // Kp
      0.15,   // Ki
      0.6,    // Kd
      190,    // pwmLimit
      300     // integral limit (anti-windup)
  );

#else

  // --- MRAC MODE (with σ-modification + Disturbance Basis) ---
  MRAC angleMRAC(
      0.90,     // a0
      0.45,     // b0
      0.00003,  // gammaA
      0.00005,  // gammaB
      0.65,     // lambda
      95,       // pwmLimit
      0.001     // sigma (robust modification)
  );

  MRAC distMRAC(
      0.90,     // a0
      0.40,     // b0
      0.00012,  // gammaA
      0.00020,  // gammaB
      1.45,     // lambda
      190,      // pwmLimit
      0.001     // sigma (robust modification)
  );

  // Disturbance Basis Function Estimator (for distance loop)
  DisturbanceBasis disturbanceEst(
      0.005,    // gammaD - adaptation rate for disturbance weights
      50.0      // max weight magnitude
  );

#endif

// ----------------------------------
unsigned long prevTime = 0;
unsigned long lastPrint = 0;

float steerFilt = 0;
float startAngle = 0; 

// --- ISE ACCUMULATORS (Req 4) ---
float headingISE = 0;
float distanceISE = 0;

// --- CAR PHYSICAL PARAMETERS ---
// MEASURE THIS ON YOUR CAR AND UPDATE IT: Distance between left and right wheel in cm
float trackWidth = 15.0; 

// --- GLOBALS CALCULATED IN SETUP ---
float turnDirection = 0; 
float circleRadius = 0;

// ----------------------------------
float wrap180(float a)
{
    while(a > 180) a -= 360;
    while(a < -180) a += 360;
    return a;
}

// ----------------------------------
void setup()
{
    Serial.begin(115200);

    motor.begin();
    encoder.begin();

    imu.begin();
    delay(1000);

    // Capture the initial heading when the robot is stationary
    startAngle = imu.getAngle();

    // 1. Compute straight-line distance to the target coordinates
    nav.compute(0, 0); 
    float straightDistance = nav.targetDistance;
    
    // Calculate the angle to the target relative to where the car is facing
    float relativeAngleToTarget = wrap180(nav.targetAngle - startAngle);

    // 2. UNIVERSAL ARC MATH: 
    // Final heading change is exactly DOUBLE the straight-line angle
    turnDirection = 2.0 * relativeAngleToTarget; 

    // Calculate the perfect radius and arc length for this specific coordinate
    float arcLength = straightDistance; 

    if (abs(relativeAngleToTarget) > 0.5) 
    {
        // TRUE RADIUS calculation (Chord length / (2 * sin(angle)))
        circleRadius = straightDistance / (2.0 * sin(abs(relativeAngleToTarget) * PI / 180.0));
        
        // Arc Length = Radius * Angle(in radians)
        arcLength = circleRadius * (abs(turnDirection) * PI / 180.0);
    }
    else 
    {
        circleRadius = 0; // Practically straight line
    }

    // 3. Overwrite Navigator targets with the curved path targets
    nav.targetDistance = arcLength; 
    nav.targetAngle = startAngle + turnDirection; 

    #ifdef USE_PID
      Serial.println("=== CONTROLLER: PID ===");
    #else
      Serial.println("=== CONTROLLER: MRAC (Adaptive Robust + Disturbance Basis) ===");
    #endif

    Serial.print("Target Coord (X,Y grid): ");
    Serial.print(nav.targetX / 55.0); Serial.print(", "); Serial.println(nav.targetY / 55.0);
    Serial.print("Straight Distance: ");
    Serial.println(straightDistance);
    Serial.print("Calculated Curve Radius: ");
    Serial.println(circleRadius);
    Serial.print("Center Arc Path to Drive: ");
    Serial.println(nav.targetDistance);
    Serial.print("Total Angle Sweep: ");
    Serial.println(turnDirection);

    prevTime = millis();
    
    encoder.reset();

    #ifdef USE_PID
      anglePID.reset();
      distPID.reset();
    #else
      angleMRAC.reset();
      distMRAC.reset();
      disturbanceEst.reset();
    #endif

    steerFilt = 0;
    headingISE = 0;
    distanceISE = 0;
}

// ----------------------------------
void loop()
{
    unsigned long now = millis();
    float dt = (now - prevTime) / 1000.0;

    if(dt <= 0) dt = 0.02;
    prevTime = now;
    
    float angle = imu.getAngle();

    // ===================================
    // ENCODER KINEMATIC CORRECTION
    // ===================================
    float leftWheelDistance = encoder.getDistance();

    #ifndef USE_PID
      float velocity = encoder.getSpeed();  // cm/s for disturbance basis
    #endif
    
    float deltaAngleDeg = wrap180(angle - startAngle);
    float deltaAngleRad = deltaAngleDeg * (PI / 180.0);
    
    // Note: If turning left makes your IMU angle POSITIVE, leave this as a '-'.
    // If turning right makes your IMU angle positive, change this to a '+'.
    float distance = leftWheelDistance + (deltaAngleRad * (trackWidth / 2.0));

    // ===================================
    // MOVE & CURVED TRAJECTORY PHASE
    // ===================================
    float remaining = nav.targetDistance - distance;

    // Stop threshold
    if(abs(remaining) < 2.0)
    {
        motor.stop();

        // --- PRINT FINAL ISE ---
        Serial.println("=============================");
        Serial.println("Curve completed. Coordinate Reached.");

        #ifdef USE_PID
          Serial.println("Controller: PID");
        #else
          Serial.println("Controller: MRAC (Adaptive Robust)");
        #endif

        Serial.print("Heading ISE:  ");
        Serial.println(headingISE, 4);
        Serial.print("Distance ISE: ");
        Serial.println(distanceISE, 4);
        Serial.println("=============================");

        while(1);
    }

    // 1. Dynamic target angle mapping
    float progress = constrain(distance / nav.targetDistance, 0.0, 1.0);
    float currentTargetAngle = startAngle + (turnDirection) * progress;

    // ===================================
    // 2. Distance Controller
    // ===================================
    float distOutput;

    #ifdef USE_PID
      distOutput = distPID.compute(
          nav.targetDistance,
          distance,
          dt
      );
    #else
      distOutput = distMRAC.compute(
          nav.targetDistance,
          distance,
          dt
      );

      // Disturbance basis function compensation
      float distComp = disturbanceEst.compute(remaining, velocity, dt);
      distOutput += distComp;
    #endif
        
    // ===================================
    // 3. Heading Controller
    // ===================================
    float headingError = wrap180(currentTargetAngle - angle);

    float angleOutput;

    #ifdef USE_PID
      angleOutput = anglePID.compute(
          0,
          -headingError,
          dt
      );
    #else
      angleOutput = 1.0 *
          angleMRAC.compute(
              0,
              -headingError,
              dt
          );
    #endif

    if(abs(headingError) < 3.0)
        angleOutput = 0;

    if(abs(remaining) < 10 && abs(headingError) < 6)
        angleOutput = 0;

    steerFilt =
        0.40 * steerFilt +
        0.60 * angleOutput;
        
    angleOutput = steerFilt;

    // ===================================
    // ISE ACCUMULATION (Req 4)
    // ===================================
    headingISE  += headingError * headingError * dt;
    distanceISE += remaining   * remaining   * dt;

    // ----------------------------------
    // MIXING SPEED & STEERING
    // ----------------------------------
    float goalWeight =
        1.0 - constrain(
            abs(remaining) /
            nav.targetDistance,
            0, 1
        );

    angleOutput *= (1.0 - 0.55 * goalWeight);
        
    int baseSpeed = constrain(distOutput, 0, 140);
        
    baseSpeed *= (1.0 - 0.45 * goalWeight);
        
    if(baseSpeed < 72 && abs(remaining) > 5)
        baseSpeed = 72;

    // ===============================================
    // FEEDFORWARD STEERING
    // Instantly skew wheels to the required arc radius
    // ===============================================
    float feedForward = 0;
    if (circleRadius > 0.1) {
        // Math: Ratio of trackWidth to Diameter times the baseSpeed
        feedForward = baseSpeed * (trackWidth / (2.0 * circleRadius));
    }
    
    // Invert the feedforward skew if turning right (negative angle)
    if (turnDirection < 0) {
        feedForward = -feedForward;
    }

    // Combine Controller correction with pure geometry Feedforward
    float finalAngleOutput = angleOutput + feedForward;
        
    int leftPWM  = baseSpeed + finalAngleOutput;
    int rightPWM = baseSpeed - finalAngleOutput;

    leftPWM  = constrain(leftPWM, 0, 255);
    rightPWM = constrain(rightPWM, 0, 255);
    
    motor.forward(leftPWM, rightPWM);

    // debug
    if(millis() - lastPrint > 100)
    {
        lastPrint = millis();
        Serial.print("Target Ang:");
        Serial.print(currentTargetAngle); 

        Serial.print(" | Cur Ang:");
        Serial.print(angle);

        Serial.print(" | Center Dist:");
        Serial.print(distance);

        Serial.print("/");
        Serial.print(nav.targetDistance);

        Serial.print(" | ISE_h:");
        Serial.print(headingISE, 2);
        Serial.print(" ISE_d:");
        Serial.print(distanceISE, 2);

        #ifndef USE_PID
          // Disturbance basis weights debug
          Serial.print(" | D[bias,visc,coul]:");
          Serial.print(disturbanceEst.getW(0), 3);
          Serial.print(",");
          Serial.print(disturbanceEst.getW(1), 3);
          Serial.print(",");
          Serial.print(disturbanceEst.getW(2), 3);
        #endif

        Serial.println();
    }
}