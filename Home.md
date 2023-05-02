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

### Schematic
Pin connections?

## Demo
[![IMAGE ALT TEXT HERE](https://img.youtube.com/vi/aUbBUd-hBLI/0.jpg)](https://www.youtube.com/watch?v=aUbBUd-hBLI)

!!Replace the video id after uploading the demo video!!

link - https://www.youtube.com/watch?v=dQw4w9WgXcQ

## Source Code
Every source code for this project is included in this repo.

**PID.h**
```cc
#include "mbed.h"

class PID {
    public: 
        float Kp, Ki, Kd;
        void initPID(float p, float i, float d, float period);
        float updatePID(float process_variable, float set_point);
    private:
        uint16_t max, error_division_factor;
        double dead_zone, error, p_error, error_d, error_sum, out;
        volatile bool PID_flag;
        uint32_t PID_elapsed_time;
        void update();
        Ticker loop;
};
```

**PID.cpp**
```cc
#include "PID.h"

void PID::initPID(float p, float i, float d, float freq) {
    Kp = p;
    Ki = i;
    Kd = d;
    loop.attach_us(callback(this, &PID::update), 1000000/freq);
}

void PID::update() {
    PID_flag = true;
}

float PID::updatePID(float process_variable, float set_point) {
    if (PID_flag) return out;
    error = (set_point - process_variable) / error_division_factor;
    error_d = error - p_error;
    error_sum += error * Ki;
    p_error = error;
    if (error_sum > max) error_sum = max;
    else if (error_sum < -max) error_sum = -max;
    out = error * Kp + error_d * Kd + error_sum;
    if (out > max) out = max;
    else if (out < -max) out = -max;
    else if (out < dead_zone && out > -dead_zone) out = 0;
    PID_flag = false;
    return out;
}
```

**main.cpp**
```cc
#include "mbed.h"
#include "PID.h"

Ticker step;

DigitalOut STEP_L(p21);
DigitalOut DIR_L(p19);

PID angle_loop;

float pitch_angle = 0;

int speed = 50;

uint32_t step_value = 1000;

void step_gen() {
    //STEP_L = !STEP_L;
    static uint32_t counter = 0;
    if (counter >= step_value) {
        counter = 0;
        STEP_L = !STEP_L;
    }
    counter++;
}

// main() runs in its own thread in the OS
int main()
{
    angle_loop.initPID(20, 0.1, 5, 250);
    step.attach_us(&step_gen, 1000);
    while (true) {
        speed = angle_loop.updatePID(20, 0);
        step_value = 10000/speed;
        DIR_L = 0;
    }
}
```

## Future Directions
We have thought of several things that can improve our self-balancing robot. By implementing these improvements, the self-balancing robot can reach new heights of versatility, user-friendliness, and potential for a wide range of applications.

- Outer PID Loop for Speed Control: An outer PID loop improves the self-balancing robot's speed control by using feedback from sensors to regulate motor speeds. This enhances stability, navigation, and maneuverability, allowing the robot to adapt to different conditions and perform complex maneuvers more efficiently.
- Remote Control + Steering: Remote control functionality with steering capabilities expands the range of applications and potential use cases for the self-balancing robot. Users can interact with the robot wirelessly and issue commands for movement and direction, facilitating seamless control and maneuverability.
- Kalman Filter for Improved Angle Sensing: A Kalman filter significantly enhances the accuracy of the robot's sensed angle. By mitigating noise, drift, and other uncertainties present in sensor readings, the Kalman filter provides a more reliable and precise representation of the robot's tilt angle. This improvement translates into enhanced stability and balance control.
- Additional Sensors for Autonomous Driving: Equipping the self-balancing robot with additional sensors enables it to perceive its environment and make intelligent decisions accordingly. These sensors provide valuable information for obstacle detection, path planning, and collision avoidance, enabling the robot to autonomously navigate its surroundings.