# Self Balancing Robot

## Team Members
Sai Kit Tang (HKUST), Hyemin Lee (KAIST), Euijun Chung (KAIST)

## Table of Contents
- [Project Idea](#-project-idea)
- [Main Parts](#-main-parts)
- [Schematic](#-schematic)
- [Source Code](#-source-code)
- [Future Direction](#-future-direction)

## Project Idea

## Main Parts
- LSM9DS1 IMU sensor
- [Nema17 Stepper Motor Kit](https://www.amazon.com/dp/B09NVL75DS)
- [OVONIC 3s LiPo Battery](https://www.amazon.com/OVONIC-2200mAh-Battery-Airplane-Helicopter/dp/B08R72ZF6N/ref=sr_1_6?crid=RDUN5WL4Y5L&keywords=3s%2Blipo%2Bbattery&qid=1681333278&sprefix=3s%2Blipo%2Bbattery%2Caps%2C161&sr=8-6&th=1)
- [A4988 Stepper Motor Drive Modules](https://www.amazon.com/dp/B0BFQZWT6R?ref_=cm_sw_r_apin_dp_S7MR364S2HXSZC5KSMJ9)
- [XT60 Connector](https://www.amazon.com/Wolfwhoop-XT60-Connector-Housing-Silicon/dp/B07C5J43ZL/ref=sr_1_8?crid=3DBE5J17M6SSD&keywords=xt60&qid=1681880289&sprefix=xt60%2Caps%2C74&sr=8-8)
- [LiPo Battery balance charger](https://www.amazon.com/Hobby-Fans-Professional-Balance-Discharger/dp/B09XC91BWJ/ref=sr_1_5?crid=L1KBPU00R8YO&keywords=lipo+charger&qid=1681880645&sprefix=lipo+charger%2Caps%2C87&sr=8-5)
- [ShareGoo 12mm Hex Wheel Rims & Tires](https://www.amazon.com/ShareGoo-Wheel-Rubber-Tires-Touring/dp/B0778NCJFL/ref=sr_1_1?keywords=sharegoo+12mm+hex+wheel+rims&qid=1681333316&sprefix=sharegoo+12mm+hex%2Caps%2C166&sr=8-1)

## Schematic and Connection Guide
### Device Setup
### Schematic

## Source Code
Every source code for this project is included in this repo.

PID.h
```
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

PID.cpp
```[PID.cpp]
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

main.cpp
```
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

## Future Direction
