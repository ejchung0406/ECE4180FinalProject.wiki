# Self Balancing Robot

## Team Members
Sai Kit Tang (HKUST), Hyemin Lee (KAIST), Euijun Chung (KAIST)

## Abstract
In this ECE4180 final project, our team designed and implemented a self-balancing robot using two stepper motors, an mBed microcontroller, and a lithium ion battery. The robot is able to balance itself on two wheels and move forward and backward.

## Table of Contents
- [Project Idea](#project-idea)
- [Main Parts](#main-parts)
- [Schematic and Design](#schematic-and-design)
- [Demo](#demo)
- [Source Code](#source-code)
- [Future Direction](#future-direction)

## Project Idea
### PID Controller - [Wiki](https://en.wikipedia.org/wiki/PID_controller#:~:text=A%20proportional%E2%80%93integral%E2%80%93derivative%20controller,continuously%20calculates%20an%20error%20value)
![image](https://user-images.githubusercontent.com/69669967/235796527-58da4d5f-e7f4-4e90-8ed8-fba71fe55b17.png)

A PID (Proportional-Integral-Derivative) controller is a popular feedback control algorithm used in various fields, including engineering and robotics. It is designed to regulate a system's behavior by continuously adjusting an output value based on the error between a desired setpoint and the actual measurement. 

The controller consists of three components: the proportional term (P), which generates an output proportional to the error; the integral term (I), which accumulates past errors to correct for steady-state errors; and the derivative term (D), which anticipates future changes by considering the rate of change of the error. By combining these three terms, the PID controller aims to achieve optimal and stable control of a system, ensuring it responds accurately and swiftly to changes in the input or disturbances. Its versatility and effectiveness have made the PID controller a widely used and respected tool in the realm of control systems.

### Balancing Robot
We built the self-balancing robot with mbed using the PID (Proportional-Integral-Derivative) controller. The PID controller continuously monitors the robot's tilt angle and generates corrective actions in real-time. By adjusting the motor speeds based on the error between the desired and actual angles, the PID controller effectively maintains the robot's equilibrium. The mbed platform provides a solid foundation for implementing the PID control system. With its impressive balancing capabilities, the self-balancing robot is a testament to the power of mbed and PID control in creating dynamic and autonomous robotic systems.

## Main Parts
- LSM9DS1 IMU sensor
- [Nema17 Stepper Motor Kit](https://www.amazon.com/dp/B09NVL75DS)
- [OVONIC 3s LiPo Battery](https://www.amazon.com/OVONIC-2200mAh-Battery-Airplane-Helicopter/dp/B08R72ZF6N/ref=sr_1_6?crid=RDUN5WL4Y5L&keywords=3s%2Blipo%2Bbattery&qid=1681333278&sprefix=3s%2Blipo%2Bbattery%2Caps%2C161&sr=8-6&th=1)
- [A4988 Stepper Motor Drive Modules](https://www.amazon.com/dp/B0BFQZWT6R?ref_=cm_sw_r_apin_dp_S7MR364S2HXSZC5KSMJ9)
- [XT60 Connector](https://www.amazon.com/Wolfwhoop-XT60-Connector-Housing-Silicon/dp/B07C5J43ZL/ref=sr_1_8?crid=3DBE5J17M6SSD&keywords=xt60&qid=1681880289&sprefix=xt60%2Caps%2C74&sr=8-8)
- [LiPo Battery balance charger](https://www.amazon.com/Hobby-Fans-Professional-Balance-Discharger/dp/B09XC91BWJ/ref=sr_1_5?crid=L1KBPU00R8YO&keywords=lipo+charger&qid=1681880645&sprefix=lipo+charger%2Caps%2C87&sr=8-5)
- [ShareGoo 12mm Hex Wheel Rims & Tires](https://www.amazon.com/ShareGoo-Wheel-Rubber-Tires-Touring/dp/B0778NCJFL/ref=sr_1_1?keywords=sharegoo+12mm+hex+wheel+rims&qid=1681333316&sprefix=sharegoo+12mm+hex%2Caps%2C166&sr=8-1)
- 3.3V Buck Converter

## Schematic and Design
### Implementation of PID controller with MBED
![image](https://user-images.githubusercontent.com/69669967/235800219-5a44592d-1449-42e1-86f3-58e548a3ec01.png)
Here is a simple schematic for our PID implementation: Raw accelerations and angular velocities measured from the IMU are fed into a PID controller, which in turn controls the stepper motors of the robot. The angle of the robot is then changed, and the new velocities and accelerations are fed back into the PID loop.

### Custom Stepper Motor Library & Complementary Filter
We built a custom stepper motor library to generate step pulses for the stepper drivers. The codes are all included in the repo.

Also, we made a complementary filter to calculate the tilt angle of the robot based on accelerometer and gyroscope measurements from the IMU.

### Mechanics
We used 3D printer to print necessary components to build the robot.

![unnamed (1)](https://user-images.githubusercontent.com/69669967/235803810-153dc95b-53e0-4f40-bf1b-9927762a78fc.png)

<p align="center"><b>Overall Structure</b></p>

![unnamed](https://user-images.githubusercontent.com/69669967/235803817-212d8e65-b360-469a-9663-15d3f52ab9fe.png)

<p align="center"><b>Side View</b></p>

![unnamed (3)](https://user-images.githubusercontent.com/69669967/235803811-35cc52bb-fd65-465b-a9d2-2cf76349f18e.png)

<p align="center"><b>Front View</b></p>

![unnamed (4)](https://user-images.githubusercontent.com/69669967/235803814-edbc7bd3-631d-42ef-91dc-56c33af18cef.png)

<p align="center"><b>Top View</b></p>


### Breadboard Setup
![image](https://user-images.githubusercontent.com/69669967/235801450-1d9c81b9-3a10-48d0-a94e-d1dc49098ff2.png)

One IMU, Two stepper motor drivers are used.

## Demo
[![IMAGE ALT TEXT HERE](https://img.youtube.com/vi/v6SMPkwJAaQ/0.jpg)](https://www.youtube.com/watch?v=v6SMPkwJAaQ)

link - https://www.youtube.com/watch?v=v6SMPkwJAaQ

Unfortunately, 3D printing of our whole chassis took too much time, so we had to build the robot with other plastic places to fix the parts such as the pillar and the breadboard. 

## Source Code
Every source code for this project is included in this repo.

**PID.h**
```cc
#include "mbed.h"
#include <cstdint>

class PID {
    public: 
        float Kp, Ki, Kd;
        void initPID(float p, float i, float d, uint16_t dead_zone, uint16_t max);
        int updatePID(float process_variable, float set_point);
        void restartPID();
    private:
        uint16_t dead_zone, max;
        double error, p_error, error_d, error_sum;
        int out;
        uint32_t PID_elapsed_time;
};
```

**PID.cpp**
```cc
#include "PID.h"
#include <cstdint>

void PID::initPID(float p, float i, float d, uint16_t dz, uint16_t MAX) {
    Kp = p;
    Ki = i;
    Kd = d;
    dead_zone = dz;
    max = MAX;
    PID_elapsed_time = us_ticker_read();
}

int PID::updatePID(float process_variable, float set_point) {
    float dt = us_ticker_read() - PID_elapsed_time;
    PID_elapsed_time = us_ticker_read();
    error = set_point - process_variable;
    error_d = (error - p_error) / dt;
    error_sum += error * dt * Ki;
    p_error = error;
    if (error_sum > max) error_sum = max;
    else if (error_sum < -max) error_sum = -max;
    out = error * Kp + error_d * Kd + error_sum;
    if (out > max) out = max;
    else if (out < -max) out = -max;
    else if (out < dead_zone && out > -dead_zone) out = 0;
    return out;
}

void PID::restartPID() {
    error_sum = 0;
    p_error = 0;
}
```

**main.cpp**
```cc
#include "mbed.h"
#include "PID.h"
#include "Stepper.h"
#include "LSM9DS1.h"
#define PI 3.14159

Ticker step;

Serial pc(USBTX, USBRX);
PID angle_loop;
Stepper Steppers(p21, p19, p14, p15);

int speed = 0;

float pitch = 0;

float set_point = -4.2;

bool start = 0;

void comFilter(float ax, float ay, float az, float gx) {
    static float angle_accel = 0;
    static uint32_t gyro_elapsed_time = us_ticker_read();
    angle_accel = atan2(ay, az);
    angle_accel *= 180.0 / PI;
    pitch -= gx * (us_ticker_read() - gyro_elapsed_time) * 0.00000000747;
    gyro_elapsed_time = us_ticker_read();
    pitch = pitch * 0.996 + angle_accel * 0.004;
}
// main() runs in its own thread in the OS
int main()
{
    pc.baud(115200);
    LSM9DS1 IMU(p9, p10, 0xD6, 0x3C);
    IMU.begin();
    if (!IMU.begin()) {
        pc.printf("Failed to communicate with LSM9DS1.\n");
    }
    IMU.calibrate(1);
    IMU.gBias[0] = -4.538422;
    IMU.gBias[1] = 0.500946;
    IMU.gBias[2] = 0.889740;
    IMU.gBiasRaw[0] = -607;
    IMU.gBiasRaw[1] = 67;
    IMU.gBiasRaw[2] = 119;
    IMU.aBias[0] = 0.048767;
    IMU.aBias[1] = 0.020691;
    IMU.aBias[2] = -0.004700;
    IMU.aBiasRaw[0] = 799;
    IMU.aBiasRaw[1] = 339;
    IMU.aBiasRaw[2] = -77;
    angle_loop.initPID(16, 0.00001, 10000, 10, 400);

    while (true) {
        IMU.readAccel();
        IMU.readGyro();
        comFilter(IMU.ax, IMU.ay, IMU.az, IMU.gx);
        if (!start) {
            float start_angle = atan2((float)IMU.ay, (float)IMU.az) * 180.0 / PI;
            if (start_angle < 1 && start_angle > -1) {
                pitch = atan2((float)IMU.ay, (float)IMU.az) * 180.0 / PI;
                angle_loop.restartPID();
                start = 1;
            }
        }
        else {
            speed = angle_loop.updatePID(pitch, set_point);
            Steppers.setSpeed(speed, 0);
        }
        if (pitch > 40 || pitch < -40) {
            start = 0;
            Steppers.setSpeed(0, 0);
        }
        pc.printf("Pitch %f, Speed: %d, Set point %f\n\r", pitch, speed, set_point);
    }
}
```

**stepper.h**
```cc
#include "mbed.h"

class Stepper {
    public: 
        Stepper(PinName step_pin_L, PinName dir_pin_L, PinName step_pin_R, PinName dir_pin_R);
        void setSpeed(int spd_L, int spd_R);
    private:
        Ticker stepTick;
        DigitalOut step_L;
        DigitalOut dir_L;
        DigitalOut step_R;
        DigitalOut dir_R;
        int speed_L;
        int speed_R;
        uint16_t step_duration_L;
        uint16_t step_duration_R;
        volatile uint16_t L_counter;
        volatile uint16_t R_counter;
        void stepGen();
};
```

**stepper.cpp**
```cc
#include "Stepper.h"

Stepper::Stepper(PinName step_pin_L, PinName dir_pin_L, PinName step_pin_R, PinName dir_pin_R)
    :step_L(step_pin_L), dir_L(dir_pin_L), step_R(step_pin_R), dir_R(dir_pin_R) {
    LPC_GPIO2->FIODIR |= (1<<5);
    stepTick.attach_us(this, &Stepper::stepGen, 20);
}

void Stepper::setSpeed(int spd_L, int spd_R) {
    speed_L = spd_L;
    if (speed_L)
        step_duration_L = 5000/abs(speed_L);
    speed_R = spd_R;
    if (speed_R)
        step_duration_R = 5000/abs(speed_R);
    dir_L = speed_L > 0;
    dir_R = speed_R > 0;
}

void Stepper::stepGen() {
    if (speed_L) {
        if (L_counter < step_duration_L)
            L_counter++;
        else if (L_counter == step_duration_L) {
            LPC_GPIO2->FIOSET |= (1<<5);
            L_counter = 0;
        }
        else
            L_counter = 0;
        if (L_counter == 1)
            LPC_GPIO2->FIOCLR |= (1<<5);
    }
    else 
        L_counter = 0;
}
```

## Future Directions
We have thought of several things that can improve our self-balancing robot. By implementing these improvements, the self-balancing robot can reach new heights of versatility, user-friendliness, and potential for a wide range of applications.

- Outer PID Loop for Speed Control: An outer PID loop improves the self-balancing robot's speed control by using feedback from sensors to regulate motor speeds. This enhances stability, navigation, and maneuverability, allowing the robot to adapt to different conditions and perform complex maneuvers more efficiently.
- Remote Control + Steering: Remote control functionality with steering capabilities expands the range of applications and potential use cases for the self-balancing robot. Users can interact with the robot wirelessly and issue commands for movement and direction, facilitating seamless control and maneuverability.
- Kalman Filter for Improved Angle Sensing: A Kalman filter significantly enhances the accuracy of the robot's sensed angle. By mitigating noise, drift, and other uncertainties present in sensor readings, the Kalman filter provides a more reliable and precise representation of the robot's tilt angle. This improvement translates into enhanced stability and balance control.
- Additional Sensors for Autonomous Driving: Equipping the self-balancing robot with additional sensors enables it to perceive its environment and make intelligent decisions accordingly. These sensors provide valuable information for obstacle detection, path planning, and collision avoidance, enabling the robot to autonomously navigate its surroundings.