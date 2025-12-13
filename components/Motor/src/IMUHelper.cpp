#include "IMUHelper.hpp"
#include "BNO08x.hpp"
#include "esp_log.h"
#include "Telemetry.hpp"
#include "SettingsHelper.hpp"
#define RAD_2_DEG 57.29577951308232f    // 180 / PI
#define DEG_2_RAD 0.017453292519943295f // PI / 180
static const char *TAG = "IMUHelper";
BNO08x IMUHelper::imu;
bno08x_euler_angle_t IMUHelper::euler;
double IMUHelper::yawOffset = 0.0; // Initialize yaw offset
bool IMUHelper::reverseYaw = false;

void IMUHelper::resetYaw()
{
    resetYaw(0.0);
    ESP_LOGI(TAG, "Yaw offset reset to: %.2f", yawOffset);
}

void IMUHelper::resetYaw(double realYaw)
{
    yawOffset = realYaw - IMUHelper::euler.z;
    ESP_LOGI(TAG, "Yaw offset reset to: %.2f", yawOffset);
}
void IMUHelper::calibrate()
{
    imu.dynamic_calibration_run_routine();
}
int IMUHelper::init()
{
    if (!imu.initialize())
    {
        ESP_LOGE("IMUHelper", "Failed to initialize IMU");
        return 1;
    }
    else
    {
        ESP_LOGI("IMUHelper", "IMU initialized successfully");
    }
    SettingsHelper::addBoolSetting("imu/rev", false);
    reverseYaw = SettingsHelper::getBoolSetting("imu/rev");
    SettingsHelper::registerBoolCallback("imu/rev", [](const std::pair<const char*, bool>& p)
                                         {
        IMUHelper::reverseYaw = p.second;
        ESP_LOGI(TAG, "IMU reverse yaw set to: %s", IMUHelper::reverseYaw ? "true" : "false");
    });
    Telemetry::subscribe("imu/command", [](const char *topic, const char *data, int data_len) // TODO: THis needs to be deprecated for main command handler
                         {
        // check if data is a string
        if (data_len <= 0) {
            ESP_LOGW(TAG, "Received empty command for IMU");
            return;
        }
        
        // Create null-terminated string from MQTT data
        std::string command(data, data_len);
        
        if (command == "calibrate") {
            IMUHelper::calibrate();
            ESP_LOGI(TAG, "IMU calibration started");
        } else if (command == "tare") {
            IMUHelper::tare();
            ESP_LOGI(TAG, "IMU tared");
        } else if (command == "reset_yaw") {
            IMUHelper::resetYaw();
            ESP_LOGI(TAG, "IMU yaw reset");
        } else {
            ESP_LOGW(TAG, "Unknown IMU command: '%s' (length: %d)", command.c_str(), data_len);
        } });

    // Register telemetry callbacks for IMU data
    // Telemetry::registerPeriodicCallback([]()
    //                                     {
    //                                         // Publish IMU data
    //                                         char buf[128];
    //                                         size_t len = sizeof(buf);
    //                                         snprintf(buf, len, "{\"x\":%.6f,\"y\":%.6f,\"z\":%.6f,\"rad_accuracy\":%.6f}", euler.x, euler.y, euler.z, euler.rad_accuracy);
    //                                         Telemetry::publishData("imu", buf);
    //                                     },
    //                                     PublishFrequency::HZ_10);
    return 0;
}
void IMUHelper::tare()
{
   // imu.rpt.rv.tare_clear();
   // imu.rpt.rv_game.tare(true, true, true);
   // imu.rpt.rv.tare(true, true, true);
    imu.rpt.rv_ARVR_stabilized.tare(true, true, true);
    imu.rpt.rv_ARVR_stabilized.tare_persist();
    imu.rpt.rv_geomagnetic.tare(true, true, true);
    imu.rpt.rv.tare_persist();
}
void IMUHelper::start()
{
    printf("Starting IMU reports...\n");
    // imu.rpt.rv_game.enable(1000UL);
    imu.disable_all_reports(); // ensure all reports are disabled before enabling desired ones
    vTaskDelay(100 / portTICK_PERIOD_MS);
    printf("Enabling ARVR report...\n");
    imu.rpt.rv_ARVR_stabilized.enable(1000UL);
    // imu.rpt.rv_geomagnetic.enable(1000UL);
    // imu.rpt.rv.enable(1000UL);

    // imu.rpt.cal_gyro.enable(100000UL);
    // imu.rpt.gravity.enable(100000UL);
    // imu.rpt.accelerometer.enable(100000UL);
    // imu.rpt.linear_accelerometer.enable(100000UL);

    // see BNO08x::bno08x_reports_t for all possible reports to enable

    // register callback to execute for all reports, 2 different methods

    // method 2, report ID param (comment method 1 out before commenting this in):
    imu.register_cb(
        [](uint8_t rpt_ID)
        {
            switch (rpt_ID)
            {
            //case SH2_ROTATION_VECTOR: 
            //    euler = imu.rpt.rv.get_euler(false);
            //    break;
            case SH2_ARVR_STABILIZED_RV:
                euler = imu.rpt.rv_ARVR_stabilized.get_euler(false);
                break;

            case SH2_GEOMAGNETIC_ROTATION_VECTOR:
                // euler = imu.rpt.rv_geomagnetic.get_euler(false);
                break;
            default:
                break;
            }
            if (IMUHelper::reverseYaw)
            {
                euler.z = -euler.z;
            }
        });
    printf("IMU reports started.\n");
}

double IMUHelper::getYaw(bool inDegrees)
{
    euler.z += IMUHelper::yawOffset; // Adjust yaw with offset

    euler.z = fmod(euler.z + M_PI*2.0, M_PI*2.0); // Normalize to [0, 2pi)
    if (euler.z > M_PI)
    {
        euler.z -= M_PI * 2.0;
    }
    return inDegrees ? IMUHelper::euler.z * RAD_2_DEG : IMUHelper::euler.z;
}