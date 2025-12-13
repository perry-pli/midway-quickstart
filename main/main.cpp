// source /Users/Dad/esp/v5.5.1/esp-idf/export.sh
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_mac.h"
#include "esp_heap_caps.h"
#define LOG_LOCAL_LEVEL ESP_LOG_VERBOSE
#include "esp_log.h"

#include "Motor.hpp"
#include "ESP32Encoder.h"
#include "driver/ledc.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <sstream>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "freertos/portmacro.h"
#include "sdkconfig.h"
#include "SNTPHelper.hpp"
#include "WifiHelper.hpp"
#include "Telemetry.hpp"
#include "Odometry.hpp"
#include "PurePursuit.hpp"
#include <IMUHelper.hpp>
#include <SettingsHelper.hpp>
#include "esp_event.h"
#include "nvs_flash.h"
#include "esp_netif.h"
#include <chrono>
#include <vector>
#include "Debouncer.hpp"
#include <cmath>

//#include "i2c.hpp"
// #include "logger.hpp"
// #include "timer.hpp"
// #include "vl53l.hpp"
#include "TCS34725.hpp"
#include "VL53L0X.hpp"
#include "LED.hpp"

// #include "jennys.hpp"
// #define JENNY 1
// #define X_START 1.6128565068493153
// #define Y_START -1.5811717465753425
// #define H_START 1.7126933813990632

#define CONFIG_ESP32_BNO08x_LOG_STATEMENTS
#define POINT_DENSITY 500
#define CIRCLE_RADIUS 0.25
// #define CCW 1
#define LINSPEED_ 0.03
#define BLINK_MS 1000
//#define THE_COLOR Color{255,0,10}
#define THE_COLOR Color{255,60,30}  // assume blue and red are swapped in old robots
#define LED_COLOR {THE_COLOR,THE_COLOR,THE_COLOR,Color{0, 0, 0},Color{0, 0, 0},Color{0, 0, 0},Color{0, 0, 0}}
// #define LED_COLOR {Color{255, 0, 0}, Color{128,128,0}, Color{0,255,0}, Color{0,128,128}, Color{0,0,255}, Color{128,0,128}, Color{0,0,0}}
//#define CMD_COLOR {Color{77,77,95}, Color{92,104,69}, Color{159,61,38}, Color{148,72,36}, Color{200,40,35}, Color{107,76,73}}

double ROBOT_WIDTH = 0.13; // in meters
int num_points = POINT_DENSITY;

#define CONNECT_WIFI 1
#define COLOR_SENSOR 1
// #define REPEAT_PATH 1
// #define WANDER 1
// VL53L0X sensor;
TCS34725 colorSensor = TCS34725();

static const char *TAG = "MAIN";

#define signum(x) ((x) > 0 ? 1 : ((x) < 0 ? -1 : 0))

enum class State
{
    OFFLINE = 0,
    IDLE = 1,
    ACTIVE_MOVING = 2,
    ACTIVE_STOPPED = 3,
    ACTIVE_WANDERING = 4,
    ESCAPED_REVERSE = 5,
    ESCAPED_ROTATE = 6,
    REVERSE_THE_OTHER_WAY = 7,
    WAITING_FOR_HUMAN = 8,
    CALIB_IMU = 9,
    SPIN_IN_PLACE = 10
};
std::map<int, float> speedChanges;
float xPoses[POINT_DENSITY];
float yPoses[POINT_DENSITY];
float LINSPEED = LINSPEED_;

ESP32Encoder encoderLeft;
ESP32Encoder encoderRight;

Motor motorLeft = Motor("left");
Motor motorRight = Motor("right");

VL53L0X sensorLeft;
VL53L0X sensorRight;

LED led;
PurePursuit purePursuit = PurePursuit(0.05); // Look ahead distance 0.05

State state = State::IDLE;
static int thresh; 
enum class RecalState { zero_cross, first_cross, second_cross, idle};
RecalState recal_state = RecalState::zero_cross;
#define CAL_D 0.0425  // distance of tape in meters
#define CAL_X0 0.0    // X position of the 2nd edge of first line
#define CAL_Y2 -0.20  // Y position of the 2nd edge of second line

// State machine for recalbiration pose based on reflectance sensor
static RecalState check_recalibrate(int reflectance) { 
    static int cal_thresh = 20;
    static Pose2d recal_pose0, recal_pose1, recal_pose2;
    static int last_reflectance = 1000;  

    if ( ((reflectance < cal_thresh && last_reflectance >= cal_thresh) || (reflectance >= cal_thresh && last_reflectance < cal_thresh))
            && (purePursuit.getPath()->getCurrentIndex() >= 0)) {
        // state transition occurs - crosses a line // threshold was 175 for newJen
        switch (recal_state)
        {
        case RecalState::zero_cross:
            recal_pose0 = Odometry::getCurrentPose();
            // Odometry::seed(Pose2d(CAL_X0, recal_pose0.getY(), recal_pose0.getHeading()));
            recal_state = RecalState::first_cross;
            printf("Pose: %.6f %.6f \n", recal_pose0.getX(), recal_pose0.getY());
            break;
        
        case RecalState::first_cross:
            recal_pose1 = Odometry::getCurrentPose();
            // recal_state = RecalState::second_cross;
            {
            double hyp1 = sqrt((recal_pose1.getY() - recal_pose0.getY())*(recal_pose1.getY() - recal_pose0.getY()) 
                            +(recal_pose1.getX() - recal_pose0.getX())*(recal_pose1.getX() - recal_pose0.getX()));
            double angle = acos( CAL_D/ (hyp1 < CAL_D? CAL_D : hyp1))*(((recal_pose1.getY()-recal_pose0.getY())*(recal_pose1.getX()-recal_pose0.getX())) >= 0? 1: -1);
            if (fabs(cos(angle - recal_pose1.getHeading())-1) > fabs(cos(angle+M_PI/2 - recal_pose1.getHeading())-1)) {
                angle += M_PI/2;
            }
            if (angle < -M_PI) {
                angle += 2 * M_PI;
            } else if (angle > M_PI) {
                angle -= 2 * M_PI;
            }
            Odometry::seed(Pose2d(CAL_X0, recal_pose1.getY(), angle));
            // motorLeft.stop();
            // motorRight.stop();
            // state = State::IDLE;
            recal_state = RecalState::zero_cross;
            printf("Hyp: %.6f %.6f %.6f %.2f\n", hyp1, CAL_X0, recal_pose1.getY(), angle*180.0/M_PI);
            }
            break;

        case RecalState::second_cross:
            recal_pose2 = Odometry::getCurrentPose();
            {
                // disbance travelled between two parallel constant x lines with spacing CAL_DX
                double hyp2 = sqrt((recal_pose2.getY() - recal_pose1.getY()) * (recal_pose2.getY() - recal_pose1.getY()) +
                                (recal_pose2.getX() - recal_pose1.getX()) * (recal_pose2.getX() - recal_pose1.getX()));
                // distance travelled between first crossing and third crossing
                //double hyp1 = sqrt((recal_pose2.getY() - recal_pose0.getY()) * (recal_pose2.getY() - recal_pose0.getY()) +
                //                (recal_pose2.getX() - recal_pose0.getX()) * (recal_pose2.getX() - recal_pose0.getX()));
                // calculate angle of travel - assuming straight line motion between all crossings
                //double angle = acos( CAL_DX/ hyp2)*(((recal_pose2.getY()-recal_pose0.getY())*CAL_DX) >= 0? 1: -1);
                //angle += CAL_DX > 0 ? 0: M_PI;
                double angle = asin( CAL_D/ hyp2)*(((recal_pose2.getX()-recal_pose1.getX())*CAL_D) >= 0? 1: -1);
                if (fabs(cos(angle - recal_pose2.getHeading())-1) > fabs(cos(M_PI + angle - recal_pose2.getHeading())-1)) {
                    angle = M_PI + angle;
                }
                if (angle < -M_PI) {
                    angle += 2 * M_PI;
                } else if (angle > M_PI) {
                    angle -= 2 * M_PI;
                }
                // printf("Hyp1: %.6f, Hyp2: %.6f, Angle: %.6f\n", hyp1, hyp2, angle);
                Odometry::seed(Pose2d(recal_pose2.getX(), CAL_Y2, angle));
                // motorLeft.stop();
                // motorRight.stop();
                // state = State::IDLE;
                ESP_LOGI(TAG, "Recalibration: Y corrections: %.3f, %.3f, %.3f", recal_pose2.getX(), CAL_Y2, angle);
            }
            recal_state = RecalState::zero_cross;
            break;

        default:
            break;
        }
        ESP_LOGI(TAG, "Reflectance switches to above/below threshold: %d", reflectance);
    }
    last_reflectance = reflectance;
    // printf("Reflectance: %d, Thresh: %d\n", reflectance, thresh);
    return recal_state;
}


static void runTheRobot(void *pvParameters)
{
    double yaw = IMUHelper::getYaw();
    std::map<double, std::pair<double, double>> distanceMap;
    int omegaChangeTimer = 0;
    const double omegaMax = 0.07;       // max turn rate (rad/s)
    const double omegaStep = 0.005;     // interpolation step
    const int omegaChangeInterval = 50; // change direction every 50 cycles (~15s if vTaskDelay is 300ms)
    int64_t reverseTimer = 0;
    int64_t rotateTimer = 0;
    int64_t rotateMaxTime = 0;
    bool needToRotateTheOtherWay = false;
    Pose2d pose, realpose;
    int hitTheLineCount = 0;

    for (int i = 0; i < POINT_DENSITY; ++i) {  // squircle
          float t = i/POINT_DENSITY*2*3.1415926; // t from 0 to 2*PI
          xPoses[i] = 1*signum(sin(t))*pow(abs(sin(t)),0.2);
          yPoses[i] = 1*signum(cos(t))*pow(abs(cos(t)),0.2)-1;
    }

    // for (int i = 0; i < 200; ++i) {  // lissajous figure
    //     float t = i/200.0*2*3.1415926; // t from 0 to 2*PI
    //     xPoses[i] = 2*sin(t+3.1415926/2);
    //     yPoses[i] = 1*sin(2*t);
    // }

    // LINE
    // for (int i = 0; i < 100; ++i) // line
    // {
    //     xPoses[i] = (i/100.0)*3;
    //     yPoses[i] = 0;
    // }
    // for (int i = 100; i < 200; ++i) // line
    // {
    //     xPoses[i] = ((200-i)/100.0)*3;
    //     yPoses[i] = 0;
    // }

    #ifdef CCW
    for (int i = 0; i < POINT_DENSITY; ++i) 
    {
        float t = i / (float)POINT_DENSITY * 2 * 3.1415926; // t from 0 to 2*PI
        xPoses[i] = CIRCLE_RADIUS * -sin(t);
        yPoses[i] = CIRCLE_RADIUS * cos(t);
    }
    #else
    /* printf("Creating clockwise circle path\n");
    for (int i = 0; i < POINT_DENSITY; ++i) 
    {
        float t = i / (float)POINT_DENSITY * 2 * 3.1415926; // t from 0 to 2*PI
        xPoses[i] = 1.5*CIRCLE_RADIUS * sin(t);
        yPoses[i] = CIRCLE_RADIUS * cos(t); 
    }
    */
    #ifdef JENNY
    // manual override for jenny's
    {
        auto xOverride = getXPoses();
        auto yOverride = getYPoses();
        for (int i = 0; i < POINT_DENSITY; ++i) {
            xPoses[i] = xOverride[i];
            yPoses[i] = yOverride[i];
        }
    }
    #endif
    #endif

    #ifdef CCW
        Odometry::seed(Pose2d({0.0, CIRCLE_RADIUS, -M_PI}));
    #else
        Odometry::seed(Pose2d({0.0, CIRCLE_RADIUS, 0})); // Seed the odometry with a starting pose squircle/circle
        IMUHelper::resetYaw(0.0);
    #endif
    purePursuit.setPath(xPoses, yPoses, POINT_DENSITY);
    purePursuit.start();
    printf("Starting main loop - state = %d \n", (int) state);
    while (true)
    {
        // printf("IMU YAW: %f\n", IMUHelper::getYaw(true));
#ifdef COLOR_SENSOR
        int reflectance = colorSensor.getClear();
        check_recalibrate(reflectance);
        
#ifndef WANDER        
        if (reflectance > thresh && state == State::ACTIVE_MOVING)
        {
            hitTheLineCount++;
        } else {
            hitTheLineCount = 0;
        }
        if (hitTheLineCount > 3) {
            // state = State::ACTIVE_STOPPED;
            // rotateTimer = 0;
            // rotateMaxTime = 0;
            // reverseTimer = esp_timer_get_time();
            // ESP_LOGW(TAG, "Reflectance threshold exceeded! Stopping. Reflectance is %d", reflectance);
        }
#endif

#ifdef WANDER
        if (reflectance > thresh)
        {
            state = State::ESCAPE_REVERSE;
            rotateTimer = 0;
            rotateMaxTime = 0;
            reverseTimer = esp_timer_get_time();
            ESP_LOGW(TAG, "Reflectance threshold exceeded! Escape sequence initiated. Reflectance is %d", reflectance);
        }
#endif
#endif

// printf("State: %d\n", (int)state);

        switch (state)
        {
#ifdef WANDER
        case State::ACTIVE_WANDERING:
        {
            // Smooth random wandering
            static double omega = 0.0;
            static double targetOmega = 0.0;
            if (++omegaChangeTimer >= omegaChangeInterval)
            {
                targetOmega = ((rand() % 200) / 100.0 - 1.0) * omegaMax; // random value in [-omegaMax, omegaMax]
                omegaChangeTimer = 0;
            }
            // Smoothly interpolate omega toward targetOmega
            if (fabs(omega - targetOmega) > omegaStep)
            {
                omega += omegaStep * ((targetOmega > omega) ? 1 : -1);
            }
            else
            {
                omega = targetOmega;
            }
            double right = LINSPEED + ROBOT_WIDTH * omega / 2.0;
            double left = LINSPEED - ROBOT_WIDTH * omega / 2.0;
            // motorLeft.set(left / 0.025);
            // motorRight.set(right / 0.025);
            motorLeft.set(0.5);
            motorRight.set(0.5);
            ESP_LOGI(TAG, "WANDER: omega=%.5f target=%.5f left=%.5f right=%.5f", omega, targetOmega, left, right);
            led.set_color_rgb(0, 255, 0);
            break;
        }
        case State::REVERSE_THE_OTHER_WAY:
        {
            if (esp_timer_get_time() - rotateTimer < 3000000)
            {
                motorLeft.set(-0.5);
                motorRight.set(0.5);
            }
            else
            {
                state = State::ACTIVE_WANDERING;
                reverseTimer = 0;
                rotateTimer = 0;
                rotateMaxTime = 0;
            }
            led.set_color_rgb(0, 0, 255);
            break;
        }
        case State::ESCAPED_REVERSE:
        {
            // Reverse for 10 seconds
            if (esp_timer_get_time() - reverseTimer < 10000000)
            {
                motorLeft.set(-0.5);
                motorRight.set(-0.5);
            }
            else
            {
                state = State::ESCAPED_ROTATE;
                reverseTimer = 0;
                rotateTimer = 0;
                rotateMaxTime = 0;
                rotateTimer = esp_timer_get_time();
                // randomly generate a rotate time between 5 and 10 seconds
                rotateMaxTime = (rand() % 5000000) + 5000000; // in microseconds
                // rotateMaxTime = 5000000;
            }
            led.set_color_rgb(255, 0, 0);

            break;
        }
        case State::ESCAPED_ROTATE:
        {

            // Rotate in place for 1.5 seconds
            if (esp_timer_get_time() - rotateTimer < rotateMaxTime)
            {
                motorLeft.set(0.5);
                motorRight.set(-0.5);
                if (reflectance < thresh)
                {
                    state = State::REVERSE_THE_OTHER_WAY;
                    reverseTimer = 0;
                    rotateTimer = 0;
                    rotateMaxTime = 0;
                    rotateTimer = esp_timer_get_time();
                }
            }
            else
            {
                state = State::ACTIVE_WANDERING;
                reverseTimer = 0;
                rotateTimer = 0;
                rotateMaxTime = 0;
            }
            led.set_color_rgb(0, 0, 255);
            break;
        }
#else
        case State::CALIB_IMU:
        {
            // Code for calibrating IMU
            led.set_color_rgb(255, 0, 0);
            motorLeft.set(1);
            motorRight.set(-1);
            printf("IMU Calibration Accuracy: ");
            printf("Accuracy: %d,  Yaw: %f \n", (int) IMUHelper::getEuler().accuracy, IMUHelper::getYaw(true));
            /* 
            static int jj=0;
            // wait until high accuracy is reached for 10 consecutive readings
            if (IMUHelper::getEuler().accuracy >= BNO08xAccuracy::HIGH)
                jj++;
            else
                jj=0;
            if (jj>=10) {
                IMUHelper::imu.dynamic_calibration_disable(BNO08xCalibrationType::all);
                jj = 0; // reset for next entry of CALIB_IMU
            }
            */
            IMUHelper::start();
            state = State::WAITING_FOR_HUMAN;
            break;
        }
        case State::WAITING_FOR_HUMAN:
        {
            // Do nothing, waiting for human intervention
            // yaw = IMUHelper::getYaw(true);
            // printf("IMU YAW while waiting: %f\n", yaw);
            motorLeft.stop();
            motorRight.stop();
            led.set_color_rgb(0, 255, 0);
            ESP_LOGW(TAG, "Taring IMU in 5 second ... ");
            vTaskDelay(5000 / portTICK_PERIOD_MS); // wait for 5 seconds
            #ifndef CONNECT_WIFI
                #ifdef CCW
                Odometry::seed(Pose2d({0.0, CIRCLE_RADIUS, -M_PI}));
                #else
                Odometry::seed(Pose2d({0.0, CIRCLE_RADIUS, 0})); // Seed the odometry with a starting pose squircle/circle
                #endif
                state = State::ACTIVE_MOVING;
            #endif
            ESP_LOGW(TAG, "Taring IMU now");
            IMUHelper::tare();
            // IMUHelper::resetYaw(); // set yaw to 0.0, i.e. tare 
            IMUHelper::resetYaw(0.0);
            Odometry::start();
            state = State::ACTIVE_MOVING;
            led.configure_blink(BLINK_MS, LED_COLOR, true, 0);
            break;
        }
        case State::ACTIVE_MOVING:
        { // Code for active moving state
            // yaw = IMUHelper::getYaw();
            // printf("IMU YAW while waiting: %f\n", yaw);
            if (!purePursuit.checkStop())
            {
                pose = Odometry::getCurrentPose();
                realpose = Odometry::getRealPose();
                purePursuit.compute(pose.getX(),
                                    pose.getY(),
                                    pose.getHeading());
                double speed = (purePursuit.getFrontorBack() >= 0? LINSPEED : -LINSPEED);
                double omega = purePursuit.getCurvature() * speed; // m^-1 v_d = 0.01 m/s
                double right = (speed + ROBOT_WIDTH * omega / 2.0);
                double left = (speed - ROBOT_WIDTH * omega / 2.0);
                if (std::max(fabs(right), fabs(left)) > 1.*LINSPEED){
                    if (fabs(right) > fabs(left)){
                        right = 1.*LINSPEED * (right/fabs(right));
                        left = left * (1.*LINSPEED/fabs(right));
                    } else {
                        left = 1.*LINSPEED * (left/fabs(left));
                        right = right * (1.*LINSPEED/fabs(left));
                    }
                }
                
                // left = right = 0.005; // temp disable turning
                printf("Yaw: %f, %f \n", pose.getHeading() * 180 / M_PI, IMUHelper::getYaw(true));
                //printf("X: %f, Y: %f, H: %f, GX: %f, GY: %f \n", pose.getX(), pose.getY(), pose.getHeading() * 180 / M_PI, purePursuit.getGoalX(), purePursuit.getGoalY());
                //printf("X: %f, Y: %f, H: %f, GX: %f, GY: %f \n", pose.getX(), pose.getY(), pose.getHeading() * 180 / M_PI, Odometry::vLeft, Odometry::vRight);

                // printf("Left: %f, Right: %f, Omega: %f, curvature: %f, X: %f, Y: %f, H: %f, Gx: %f, Gy: %f\n", left, right, omega, purePursuit.getCurvature(), pose.getX(), pose.getY(), pose.getHeading() * 180 / M_PI, purePursuit.getGoalX(), purePursuit.getGoalY());
                motorLeft.setReferenceMetersPerSec(left);
                motorRight.setReferenceMetersPerSec(right);
                // Telemetry::publishData("path_step", purePursuit.getPath()->getCurrentIndex());
            }
            else
            {
                #ifdef CONNECT_WIFI
                    #ifdef REPEAT_PATH
                        purePursuit = PurePursuit(0.05);
                        purePursuit.setPath(xPoses, yPoses, num_points);
                        purePursuit.start();               
                        printf("restarting\n");
                    #else
                        motorLeft.stop();
                        motorRight.stop();
                        ESP_LOGW(TAG, "Reached the goal!");
                        led.set_blink_on(false);
                        led.set_color_rgb(255, 0, 0);
                        state = State::IDLE;
                    #endif
                #else
                    purePursuit = PurePursuit(0.10);
                    purePursuit.setPath(xPoses, yPoses, POINT_DENSITY);
                    purePursuit.start();
                #endif
                // motorLeft.stop();
                // motorRight.stop();
                // ESP_LOGW(TAG, "Reached the goal!");
            }
            break;
        }
        case State::SPIN_IN_PLACE:
        {
            // Spin in place
            ESP_LOGI(TAG, "Spinning in place");
            motorLeft.setReferenceMetersPerSec(LINSPEED);
            motorRight.setReferenceMetersPerSec(-LINSPEED);
            break;
        }
#endif
        case State::ACTIVE_STOPPED:
        {
            // STOPPPPPPPPP
            led.configure_blink(500, {Color{255,0,0}, Color{0,0,0}}, true, 0);
            motorLeft.brake();
            motorRight.brake();
            vTaskDelete(NULL);
            break;
        }
        default:
        {
            break;
        }
        }
        vTaskDelay(50 / portTICK_PERIOD_MS);
        // ESP_LOGI(TAG, "State: %d, Reflectance: %d", (int)state, reflectance);
    }
}

static void setupHardware(void)
{
    led.init();
    led.set_color_rgb(255, 255, 255);
    // Add timeout for IMUHelper::init()
    {
        const int timeout_ms = 10000;
        int elapsed = 0;
        bool imu_init_done = false;
        TaskHandle_t imuInitTask;
        auto imuInitWrapper = [](void *param)
        {
            ESP_LOGI(TAG, "Starting of IMUHelper::init() ");
            if (IMUHelper::init() == 0)
            {
                // IMUHelper::start();  // wait for calibration before starting - PL debug/change
                vTaskDelete(NULL);
                ESP_LOGI(TAG, "IMUHelper::init() started");
            } else {
                ESP_LOGE(TAG, "IMUHelper::init() failed");
                vTaskSuspend(NULL);
            }
            ESP_LOGW(TAG, "End of IMUHelper::init() ");
        };
         
        xTaskCreate(imuInitWrapper, "IMUInitTask", 8192, NULL, 5, &imuInitTask);
        while (!imu_init_done && elapsed < timeout_ms)
        {
            vTaskDelay(10 / portTICK_PERIOD_MS);
            elapsed += 10;
            // If the task is deleted, init is done
            if (eTaskGetState(imuInitTask) == eDeleted)
            {
                imu_init_done = true;
                Odometry::setUseImu(true);
                printf("IMU Calibration State \n");
                state = State::CALIB_IMU;
            }
        }
        if (!imu_init_done)
        {
            ESP_LOGE(TAG, "IMUHelper::init() timeout");
            Odometry::setUseImu(false);
            vTaskDelete(imuInitTask);
            state = State::WAITING_FOR_HUMAN;
        }
    }
    // Odometry::setUseImu(true); // forced true / false for testing without IMU
#ifdef WANDER
    state = State::ACTIVE_WANDERING;
//#else
        // state = State::WAITING_FOR_HUMAN;
        // state = State::CALIB_IMU;
#endif

    if (i2c_driver_install(I2C_NUM_0, I2C_MODE_MASTER, 0, 0, 0) == ESP_OK)
    {
        ESP_LOGI(TAG, "I2C driver installed successfully");
        i2c_config_t config = {
            .mode = I2C_MODE_MASTER,
            .sda_io_num = 21,
            .scl_io_num = 22,
            .sda_pullup_en = true,
            .scl_pullup_en = true,
            .master = {.clk_speed = 100000}};
        if (i2c_param_config(I2C_NUM_0, &config))
        { // Config failed
            i2c_driver_delete(I2C_NUM_0);
            ESP_LOGE(TAG, "I2C param config failed");
        }
        else
        {
            ESP_LOGI(TAG, "I2C param config successful");
        }
        i2c_set_timeout(I2C_NUM_0, 80000); // Clock stretching
        i2c_filter_enable(I2C_NUM_0, 5);
    }
    else
    {
        ESP_LOGE(TAG, "Failed to install I2C driver");
        state = State::ACTIVE_STOPPED;
    }

    #ifdef COLOR_SENSOR
    colorSensor.init(I2C_NUM_0, GPIO_NUM_5);
    #endif

//    encoderLeft.attachFullQuad(34, 35);
//    encoderRight.attachFullQuad(36, 39);
    encoderLeft.attachFullQuad(GPIO_NUM_34, GPIO_NUM_35);
    encoderRight.attachFullQuad(GPIO_NUM_36, GPIO_NUM_39);

    motorLeft.setup(GPIO_NUM_13, GPIO_NUM_12, GPIO_NUM_16, LEDC_TIMER_0, LEDC_CHANNEL_0, encoderLeft);
    motorRight.setup(GPIO_NUM_27, GPIO_NUM_14, GPIO_NUM_4, LEDC_TIMER_0, LEDC_CHANNEL_1, encoderRight);
    motorLeft.setPIDConstants(0.9549297, 0.047746485, 0.00, 0.24, 1.7);
    motorRight.setPIDConstants(0.9549297, 0.047746485, 0.00, 0.24, 1.7);

    motorLeft.testDirection();
    motorRight.testDirection();

    Odometry::setup(
        []()
        { return motorLeft.getMotorSpeedMetersPerSec(); },
        []()
        { return motorRight.getMotorSpeedMetersPerSec(); },
        []()
        { return motorLeft.getDistanceM(); },
        []()
        { return motorRight.getDistanceM(); },
        []()
        { return IMUHelper::getYaw(); } // Get yaw from IMU
        // 50                               // Update period in milliseconds
    );

    SettingsHelper::applySettings();
}

#ifdef CONNECT_WIFI
static void connect_wifi(void *pvParameters)
{
    SNTPHelper::init();
    WifiHelper::init();
    vTaskDelay(5000 / portTICK_PERIOD_MS); // wait 5 second for wifi to init
    Telemetry::init();
    SNTPHelper::start();
    SNTPHelper::waitForSync();
    SNTPHelper::print_current_time();
    Telemetry::waitForConnection();

    SubscriptionHandle ledHandle = Telemetry::subscribe("led", [](const char *topic, const char *data, int data_len)
                                                    {
            // parse data in string formation r,g,b
        ESP_LOGI(TAG, "Received LED command: %.*s", data_len, data);
        // Handle the command
        uint8_t r = 0, g = 0, b = 0;
        sscanf(data, "%hhu,%hhu,%hhu", &r, &g, &b);
        led.set_color_rgb(r, g, b);
        led.set_blink_on(false);
    });
    SubscriptionHandle handlePos = Telemetry::subscribe("pos", [](const char *topic, const char *data, int data_len)
                                                        {

        const char* ptr = data; // + 3;
        float x = 0;
        memcpy(&x, ptr, sizeof(float));
        ptr += sizeof(float);
        float y = 0;
        memcpy(&y, ptr, sizeof(float));
        ptr += sizeof(float);
        ESP_LOGI(TAG, "Received position command: x=%f, y=%f", x, y);
        Vector2d cam_pos;
        cam_pos << x, y;  
        //Pose2d realpose;
        //realpose = Odometry::getRealPose();
        //cam_pos << realpose.getX(), realpose.getY();  // use simulated pose
        Odometry::do_cam_update(cam_pos);
        // Odometry::seed(Pose2d(x, y, Odometry::getCurrentPose().getHeading()));
    });
    SubscriptionHandle handleCommand = Telemetry::subscribe("command", [](const char *topic, const char *data, int data_len)
                                                            {
        ESP_LOGI(TAG, "Received command: %.*s", data_len, data);
        // Handle the command
        if (strncmp(data, "set", 3) == 0)
        {
            const char* ptr = data + 3;
            int state = 0;
            memcpy(&state, ptr, sizeof(int));
            if (state < 0 || state > (int)State::SPIN_IN_PLACE) {
                ESP_LOGW(TAG, "Invalid state value: %d", state);
            } else {
                ESP_LOGI(TAG, "Setting state to %d", state);
                ::state = static_cast<State>(state);
                printf("State set to %d \n", state);
            }
        }
        else if (strncmp(data, "stop", data_len) == 0)
        {
            ESP_LOGI(TAG, "Stopping the robot");
            motorLeft.stop();
            motorRight.stop();
            ::state = State::IDLE;
        }
        else if (strncmp(data, "respos", 6) == 0)
        {
            // Format: "respos,x,y,heading"
            float x = 0, y = 0, heading = 0;
            // copy into a null-terminated buffer since data may not be null-terminated
            const int BUF_SZ = 128;
            char buf[BUF_SZ];
            int copy_len = data_len < (BUF_SZ - 1) ? data_len : (BUF_SZ - 1);
            memcpy(buf, data, copy_len);
            buf[copy_len] = '\0';

            // Expect prefix "respos," then three floats separated by commas
            char *p = buf;
            if (strncmp(p, "respos,", 7) != 0) {
                ESP_LOGW(TAG, "Malformed respos command: %.*s", data_len, data);
            } else {
                p += 7; // move past "respos,"
                char *endptr = nullptr;
                x = strtof(p, &endptr);
                if (endptr == p) {
                    ESP_LOGW(TAG, "Malformed respos command (x): %.*s", data_len, data);
                } else {
                    p = endptr;
                    if (*p == ',') ++p;
                    y = strtof(p, &endptr);
                    if (endptr == p) {
                        ESP_LOGW(TAG, "Malformed respos command (y): %.*s", data_len, data);
                    } else {
                        p = endptr;
                        if (*p == ',') ++p;
                        heading = strtof(p, &endptr);
                        if (endptr == p) {
                            ESP_LOGW(TAG, "Malformed respos command (heading): %.*s", data_len, data);
                        } else {
                            ESP_LOGI(TAG, "Resetting odometry to x=%f, y=%f, heading=%f", x, y, heading);
                            Odometry::seed(Pose2d(x, y, heading));
                            Odometry::realseed(Pose2d(x, y, heading));
                        }
                    }
                }
            }
        }

        // Original sscanf-based parsing (kept commented for reference)
        /*
        else if (strncmp(data, "respos", 6) == 0)
        {
            // Format: "respos,x,y,heading"
            float x = 0, y = 0, heading = 0;
            int parsed = sscanf(data, "respos,%f,%f,%f", &x, &y, &heading);
            if (parsed == 3) {
                ESP_LOGI(TAG, "Resetting odometry to x=%f, y=%f, heading=%f", x, y, heading);
                Odometry::seed(Pose2d(x, y, heading));
                Odometry::realseed(Pose2d(x, y, heading));
            } else {
                ESP_LOGW(TAG, "Malformed respos command: %.*s", data_len, data);
            }
        }
        */
        else if (strncmp(data, "load_path", 9) == 0)
        {
            // Format: "load_pathAxyxyxy..." where A is int, x/y are floats
            if (data_len < 9 + sizeof(int)) {
                ESP_LOGW(TAG, "Malformed load_path command: too short");
            } else {
                // Pointer to start of packed data
                // Updated buffer size to 4096 bytes. Max points would now be 121+3*1024/(2*4)=121+384=505
                // Crashes when n > 121 when buffer size was 1024. Buffer was set to 1024 bytes in JS side in"C:\esp\v5.4.1\esp-idf\components\mqtt\Kconfig" is too small.
                // Default buffer size is now 4096 set in idf.py menuconfig - then search("/") for MQTT_BUF_SIZE
                const char* ptr = data + 9;
                int n = 0;
                memcpy(&n, ptr, sizeof(int));
                num_points = n;
                ptr += sizeof(int);
                if (n > POINT_DENSITY) n = POINT_DENSITY;
                if (data_len < 9 + sizeof(int) + n * 2 * sizeof(float)) {
                    ESP_LOGW(TAG, "Malformed load_path command: not enough data for %d points", n);
                } else {
                    for (int i = 0; i < n; ++i) {
                        float x, y;
                        memcpy(&x, ptr, sizeof(float));
                        ptr += sizeof(float);
                        memcpy(&y, ptr, sizeof(float));
                        ptr += sizeof(float);
                        xPoses[i] = x;
                        yPoses[i] = y;
                        // printf("i-(x,y) = %d: (%f, %f)\n",i,x,y);
                    }
                    ESP_LOGI(TAG, "Loaded path with %d points. x[0]=%f, y[0]=%f", n, xPoses[0], yPoses[0]);
                    printf("Loaded path with %d points. x[0]=%f, y[0]=%f, x[%d]=%f, y[%d]=%f\n", n, xPoses[0], yPoses[0], n-1, xPoses[n-1], n-1, yPoses[n-1]);
                    purePursuit.setPath(xPoses, yPoses, n);
                    purePursuit.start();
                    state = State::ACTIVE_MOVING;
                    led.configure_blink(BLINK_MS, LED_COLOR, true, 0);
                }
            }
        }
        else if (strncmp(data, "led", 3) == 0)
        {
            // Format: "ledA[r,g,b][r,g,b]..." where A is int, followed by A sets of 3 uint8_t values for r,g,b
            if (data_len < 3 + sizeof(char)) {
                ESP_LOGW(TAG, "Malformed led command: too short");
            } else {
                const char* ptr = data + 3;
                char n = 0;
                memcpy(&n, ptr, sizeof(char));
                ptr += sizeof(char);
                if (data_len < 3 + sizeof(char)*(n * 3+1)) {
                    ESP_LOGW(TAG, "Malformed led command: not enough data for %d colors", n);
                } else {
                    std::vector<Color> colors;
                    for (int i = 0; i < n; ++i) {
                        uint8_t r = ptr[0];
                        uint8_t g = ptr[1];
                        uint8_t b = ptr[2];
                        colors.push_back(Color{r, g, b});
                        ptr += 3;
                        printf("Color %d: R=%d G=%d B=%d\n", i, r, g, b);
                    }
                    ESP_LOGI(TAG, "Loaded LED pattern with %d colors. First: R=%d G=%d B=%d", n, colors[0].r, colors[0].g, colors[0].b);
                    led.change_blink_pattern(colors);
                }
            }
        }
        else if (strncmp(data, "load_led", 8) == 0)
        {
            // Format: "load_ledrgb" r,g,b are 3 chars
            if (data_len < 3 + sizeof(char)) {
                ESP_LOGW(TAG, "Malformed led command: too short");
            } else {
                const char* ptr = data + 8;
                if (data_len < 8 + sizeof(char)*(3)) {
                    ESP_LOGW(TAG, "Malformed led command: not enough data for RGB");
                } else {
                    uint8_t r = ptr[0];
                    uint8_t g = ptr[1];
                    uint8_t b = ptr[2];
                    printf("Color set to R=%d G=%d B=%d\n", r, g, b);
                    ESP_LOGI(TAG, "Set LED to: R=%d G=%d B=%d", r, g, b);
                    led.set_color_rgb(r, g, b);
                }
            }
        }
        else
        {
            ESP_LOGW(TAG, "Unknown command: %.*s", data_len, data);
        } 
    });
    vTaskDelete(NULL);  // moved here from 667
}

#endif



extern "C" void app_main()
{

    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    SettingsHelper::init();
    // printf("2 second delay to connect power to IMU...\n");
    // vTaskDelay(2000 / portTICK_PERIOD_MS); 
    setupHardware();
    // printf("IMU Product IDs:\n");
    // IMUHelper::imu.print_product_ids();
    #ifdef CONNECT_WIFI
        xTaskCreate(connect_wifi, "connect_wifi", 8192, NULL, 5, NULL);
        printf("Waiting for wifi...\n");
        vTaskDelay(10000 / portTICK_PERIOD_MS); // wait 10 second for wifi to init
        printf("Setting up odometry publishing ...\n");
        Odometry::setupPublishing(50);    // Update period in milliseconds
    #endif
    
    SettingsHelper::addDoubleSetting("robotWidth", ROBOT_WIDTH);
    ROBOT_WIDTH = SettingsHelper::getDoubleSetting("robotWidth");
    SettingsHelper::registerDoubleCallback("robotWidth", [](const std::pair<const char *, double> &setting)
                                           {
        ROBOT_WIDTH = setting.second;
        ESP_LOGI(TAG, "Set robot width to %f", ROBOT_WIDTH); });


    // Set up BNO08x again
    // printf("BNO8x initialize %d \n", (int) IMUHelper::imu.initialize());
    // IMUHelper::start();

    ESP_LOGI(TAG, "STARTING");

    SettingsHelper::addIntSetting("tcs/thresh", 150);
    thresh = SettingsHelper::getIntSetting("tcs/thresh");
    SettingsHelper::registerIntCallback("tcs/thresh", [](const std::pair<const char *, int> &p)
                                        {
        thresh = p.second;
        ESP_LOGI(TAG, "TCS threshold set to: %d", p.second); });

    uint8_t mac[6];
    char macString[13];
    esp_efuse_mac_get_default(mac);
    snprintf(macString, sizeof(macString), "%02x%02x%02x%02x%02x%02x", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    printf("MAC Address: %s\n", macString);

        ESP_LOGI(TAG, "Calibrating IMU...");
    IMUHelper::calibrate();
        ESP_LOGI(TAG, "IMU Calibration complete.");
    IMUHelper::imu.dynamic_calibration_enable(BNO08xCalSel::magnetometer);
        ESP_LOGI(TAG, "Restarted dynamic calibration for magnetometer.");

    TaskHandle_t robotHandle;
    xTaskCreate(runTheRobot, "runTheRobot", 10240, NULL, 5, &robotHandle);
    
#ifdef COLOR_SENSOR
    Color thecolor = colorSensor.getColor();
    vTaskDelay(2000 / portTICK_PERIOD_MS); // wait for sensor to stabilize
    thecolor = colorSensor.getColor();
    printf("Initial Color Readings R:%d G:%d B:%d\n", thecolor.r, thecolor.g, thecolor.b);

    // Find best match in CMD_COLOR use it to set LINSPEED
    // Color cmd_colors[] = CMD_COLOR;
    // const int CMD_COUNT = sizeof(cmd_colors) / sizeof(cmd_colors[0]);
    // int bestIdx = -1;
    // double bestDist = 1e12;
    // for (int i = 0; i < CMD_COUNT; ++i) {
    //     double dr = (double)thecolor.r - (double)cmd_colors[i].r;
    //     double dg = (double)thecolor.g - (double)cmd_colors[i].g;
    //     double db = (double)thecolor.b - (double)cmd_colors[i].b;
    //     double dist = sqrt(dr * dr + dg * dg + db * db);
    //     if (dist < bestDist) {
    //         bestDist = dist;
    //         bestIdx = i;
    //     }
    // }
    // if (bestIdx >= 0  && bestDist < 20) {
    //     printf("Best CMD_COLOR index=%d dist=%.2f \n", bestIdx, bestDist);
    //     // LINSPEED = (bestIdx+1)*0.5;  // 0.5, 1.0, 1.5, 2.0, 2.5, 3.0
    // } else {
    //     printf("No CMD_COLOR entries found\n");
    //     printf("Best CMD_COLOR index=%d dist=%.2f \n", bestIdx, bestDist);
    // }
#endif
}