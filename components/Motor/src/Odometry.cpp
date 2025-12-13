#include "Odometry.hpp"
#include <cmath>
#include "Telemetry.hpp"
#include "IMUHelper.hpp"
#include <vector>
#include <numeric>
#include <Eigen/Dense> // Essential for linear algebra

#define ROBOT_WIDTH 0.13 // in meters
#define IMU_ALPHA 0.05 // Weight for IMU heading in IMU sensor fusion

// Define common Eigen types for better readability
using Vector3d = Eigen::Vector3d;
using Vector2d = Eigen::Vector2d;
using Matrix3d = Eigen::Matrix3d;
using Matrix2d = Eigen::Matrix2d;

// Initial estimate covariance
Matrix3d P = 0.001 * Matrix3d::Identity();
const Matrix2d I2 = Matrix2d::Identity();
const Eigen::Matrix<double, 2, 3> C_mat = (Eigen::Matrix<double, 2, 3>() << 
    I2, Vector2d::Zero()).finished();

// Continuous co-variance update 
void find_dP(double theta_hat, const Matrix3d& P, double ds, double dt,
             Matrix3d& dP);

static const char* TAG = "Odometry";
std::mutex Odometry::poseMutex; // Mutex for thread-safe access to currentPose
Pose2d Odometry::currentPose(0.0, 0.0, 0.0); // Initialize current pose
Pose2d Odometry::realpose(0.0, 0.0, 0.0); // Initialize real pose

double Odometry::lastUpdateTime = 0.0; // Initialize last update time
double Odometry::previousHeading = 0.0; // Initialize previous heading
double Odometry::lastRightDistance = 0.0;
double Odometry::lastLeftDistance = 0.0;

std::function<double(void)> Odometry::vLeft = []() { return 0.0; }; // Default left wheel velocity function
std::function<double(void)> Odometry::vRight = []() { return 0.0; }; // Default right wheel velocity function
std::function<double(void)> Odometry::DLeft = []() { return 0.0; };
std::function<double(void)> Odometry::DRight = []() { return 0.0; };
std::function<double(void)> Odometry::heading = []() { return 0.0; }; // Default heading function
esp_timer_handle_t Odometry::timerHandle; // Timer handle for periodic updates
bool Odometry::useImu = false; // Flag to determine if IMU should be used
int Odometry::periodMs = 50; // Default period in milliseconds
void Odometry::timer(void* arg) { //TODO replace w/ normal
    // updateSimple(Odometry::vLeft(), Odometry::vRight(), Odometry::heading(), esp_timer_get_time());
    if (useImu)
        // updateSimple(Odometry::vLeft(), Odometry::vRight(), Odometry::heading(), esp_timer_get_time());
        updateWImu2(Odometry::DLeft(), Odometry::DRight(), Odometry::heading(), esp_timer_get_time());
    else
        updateSimpleNoImu2(Odometry::DLeft(), Odometry::DRight(), esp_timer_get_time());
        // updateWImu2(Odometry::DLeft(), Odometry::DRight(), Odometry::heading(), esp_timer_get_time());
        // updateSimpleNoImu(Odometry::vLeft(), Odometry::vRight(), esp_timer_get_time());
}

void Odometry::setup(std::function<double(void)> vLeft, std::function<double(void)> vRight, 
                    std::function<double(void)> DLeft, std::function<double(void)> DRight, 
                    std::function<double(void)> heading) {
    // Store the wheel velocity and heading functions
    Odometry::vLeft = vLeft;
    Odometry::vRight = vRight;
    Odometry::heading = heading;
    Odometry::periodMs = periodMs; // get rid of later
    Odometry::DLeft = DLeft;
    Odometry::DRight = DRight;
    esp_timer_create_args_t timer_args = {
        .callback = timer,
        .arg = NULL,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "OdometryTimer",
        .skip_unhandled_events = false
    };
    esp_timer_create(&timer_args, &timerHandle);

    // Moved to separate startup function
    // char buf[30];
    // //double poseBuf[3];
    // Telemetry::registerPeriodicCallback([&buf]() {
    //     // Publish the current pose periodically
    //     Pose2d pose = Odometry::getCurrentPose();
    //     snprintf(buf, sizeof(buf), "%.3f/%.3f/%.3f", pose.getX(), pose.getY(), pose.getHeading());

    //     // poseBuf[0] = pose.getX();
    //     // poseBuf[1] = pose.getY();
    //     // poseBuf[2] = pose.getHeading();
    //     // pose.toString(buf, sizeof(buf));
    //     // memcpy(buf, poseBuf, sizeof(poseBuf));
    //     Telemetry::publishData("odometry/pose", buf);
    // }, PublishFrequency::HZ_10); // Adjust frequency as needed
    // printf("Odometry publishing complete with period %d ms\n", periodMs);
}

void Odometry::setupPublishing(int periodMs) {
    Telemetry::registerPeriodicCallback([&]() {
        // Publish the current pose periodically
        Pose2d pose = Odometry::getCurrentPose();
        char buf[30];
        snprintf(buf, sizeof(buf), "%.3f/%.3f/%.3f", pose.getX(), pose.getY(), pose.getHeading());
        Telemetry::publishData("odometry/pose", buf);
    }, PublishFrequency::HZ_10); // Adjust frequency as needed
    printf("Odometry setup complete with period %d ms\n", periodMs);

    // char buf[30];
    // //double poseBuf[3];
    // Telemetry::registerPeriodicCallback([&buf]() {
    //     // Publish the current pose periodically
    //     Pose2d pose = Odometry::getCurrentPose();
    //     snprintf(buf, sizeof(buf), "%.3f/%.3f/%.3f", pose.getX(), pose.getY(), pose.getHeading());

    //     // poseBuf[0] = pose.getX();
    //     // poseBuf[1] = pose.getY();
    //     // poseBuf[2] = pose.getHeading();
    //     // pose.toString(buf, sizeof(buf));
    //     // memcpy(buf, poseBuf, sizeof(poseBuf));
    //     Telemetry::publishData("odometry/pose", buf);
    // }, PublishFrequency::HZ_10); // Adjust frequency as needed
    // printf("Odometry publishing complete with period %d ms\n", periodMs);
}

void Odometry::start() {
    esp_timer_start_periodic(timerHandle, periodMs* 1000); // Convert milliseconds to microseconds
}

Pose2d Odometry::update(double vLeft, double vRight, double headingRad, uint64_t tt) {
    std::lock_guard<std::mutex> lock(poseMutex); // Lock for thread safety

    // Update the odometry information based on the wheel velocities and heading
    double dt = (tt - lastUpdateTime) / 1000000.0; // Convert microseconds to seconds
    lastUpdateTime = tt;
    if (dt > 1) {
        return getCurrentPose(); // If the time difference is too large, return the last known pose
    }
    double linearVelocity = (vLeft + vRight) / 2.0; // Average of left and right wheel velocities

    Twist2d twist = Twist2d(linearVelocity * dt, 0.0, headingRad - previousHeading);
    currentPose = currentPose.exp(twist);
    previousHeading = headingRad;

    return currentPose;
}

void Odometry::seed(Pose2d pose) {
    // Seed the odometry with a specific pose
    std::lock_guard<std::mutex> lock(poseMutex); // Lock for thread safety
    IMUHelper::resetYaw(pose.getHeading());
    ESP_LOGI(TAG, "RESETTING YAW current yaw is %f", IMUHelper::getYaw());
    currentPose = pose;
}

void Odometry::realseed(Pose2d pose) {
    // Seed the odometry with a specific pose
    // std::lock_guard<std::mutex> lock(poseMutex); // Lock for thread safety
    ESP_LOGI(TAG, "RESETTING simulated pose");
    realpose = pose;
}

/*
Pose2d Odometry::updateSimple(double vLeft, double vRight, double headingRad, uint64_t tt) {
    std::lock_guard<std::mutex> lock(poseMutex); // Lock for thread safety
    // Update the odometry information based on the wheel velocities and current time
    double dt = (tt - lastUpdateTime) / 1000000.0; // Convert microseconds to seconds
    lastUpdateTime = tt;
    if (dt > 1) {
        return getCurrentPose(); // If the time difference is too large, return the last known pose
    }
    double linearVelocity = (vLeft + vRight) / 2.0; // Average of left and right wheel velocities
    double angularVelocity = (vRight - vLeft) / ROBOT_WIDTH; // Difference gives the angular velocity

    //keep heading within [-pi, pi]
    double encoderHeading = currentPose.getHeading() + angularVelocity * dt;

    double normEncoder = fmod(encoderHeading + 2*M_PI, 2*M_PI);
    double normImu = fmod(headingRad + 2*M_PI, 2*M_PI);
    double diff = normEncoder - normImu;
    diff = fmod(diff + 2*M_PI, 2*M_PI);
    if (fabs(diff) > M_PI) diff = -2*M_PI + diff;
    
    
    double fusedHeading = normImu + diff * 0.5;
    fusedHeading = fmod(fusedHeading + 2*M_PI, 2*M_PI);

    // printf("Fused: %f enc: %f imu: %f\n", fusedHeading*180.0/M_PI, currentPose.getHeading()*180.0/M_PI, headingRad*180.0/M_PI);
    currentPose = Pose2d(
        currentPose.getX() + linearVelocity * dt * cos(headingRad),
        currentPose.getY() + linearVelocity * dt * sin(headingRad),
        headingRad
    );
    return currentPose;
}
*/

/*
Pose2d Odometry::updateSimpleNoImu(double vLeft, double vRight, uint64_t tt) {
        // Update the odometry information based on the wheel encoder count change and current time
    double dt = (tt - lastUpdateTime) / 1000000.0; // Convert microseconds to seconds
    lastUpdateTime = tt;
    if (dt > 1) {
        return getCurrentPose(); // If the time difference is too large, return the last known pose
    }
    double linearVelocity = (vLeft + vRight) / 2.0; // Average of left and right wheel velocities
    double angularVelocity = (vRight - vLeft) / ROBOT_WIDTH; // Difference gives the angular velocity
    //keep heading within [-pi, pi]
    double newHeading = currentPose.getHeading() + angularVelocity * dt;
    if (newHeading < -M_PI) {
        newHeading += 2 * M_PI;
    } else if (newHeading > M_PI) {
        newHeading -= 2 * M_PI;
    }

    currentPose = Pose2d(
        currentPose.getX() + linearVelocity * dt * cos(currentPose.getHeading()),
        currentPose.getY() + linearVelocity * dt * sin(currentPose.getHeading()),
        newHeading
    );
    return currentPose;
}
*/

Pose2d Odometry::updateSimpleNoImu2(double DLeft, double DRight, uint64_t tt) {
        // Update the odometry information based on the wheel velocities and current time
    double dt = (tt - lastUpdateTime) / 1000000.0; // Convert microseconds to seconds
    lastUpdateTime = tt;
    if (dt > 1) {
        return getCurrentPose(); // If the time difference is too large, return the last known pose
    }
    double leftDist = DLeft;
    double rightDist = DRight;
    double ds = ((leftDist - lastLeftDistance) + (rightDist - lastRightDistance))/2.0;
    double dturn = ((rightDist - lastRightDistance) - (leftDist - lastLeftDistance))/ROBOT_WIDTH;
    double newHeading = currentPose.getHeading() + dturn;
        //keep heading within [-pi, pi]
    if (newHeading < -M_PI) {
        newHeading += 2 * M_PI;
    } else if (newHeading > M_PI) {
        newHeading -= 2 * M_PI;
    }
    currentPose = Pose2d(
        currentPose.getX() + ds * cos(currentPose.getHeading()),
        currentPose.getY() + ds * sin(currentPose.getHeading()),
        newHeading
    ); 

    /* Simulated slip 
    float Lslip = 1.0, Rslip = 1.0;
    ds = ((leftDist - lastLeftDistance)*Lslip + (rightDist - lastRightDistance)*Rslip)/2;
    dturn = ((rightDist - lastRightDistance)*Rslip - (leftDist - lastLeftDistance)*Lslip)/ROBOT_WIDTH;
    newHeading = realpose.getHeading() + dturn;
        //keep heading within [-pi, pi]
    if (newHeading < -M_PI) {
        newHeading += 2 * M_PI;
    } else if (newHeading > M_PI) {
        newHeading -= 2 * M_PI;
    }
    realpose = Pose2d(realpose.getX() + ds * cos(realpose.getHeading()),
                realpose.getY() + ds * sin(realpose.getHeading()),
                newHeading);
    */
    //printf("     Pose - X: %f, Y: %f, H: %f\n", currentPose.getX(), currentPose.getY(), currentPose.getHeading() * 180 / M_PI);
    //printf("Real Pose - X: %f, Y: %f, H: %f\n", realpose.getX(), realpose.getY(), realpose.getHeading() * 180 / M_PI);
    Matrix3d dP;
    find_dP(currentPose.getHeading(), P, ds, dt, dP);
    P += dP;
    lastLeftDistance = leftDist;
    lastRightDistance = rightDist;

    //char buf[96];
    //currentPose.toString(buf, sizeof(buf));
    //Telemetry::publishData("odometry/pose", buf);

    return currentPose;
}

Pose2d Odometry::updateWImu2(double DLeft, double DRight, double headingRad, uint64_t tt) {
        // Update the odometry information based on the wheel velocities and current time
    double dt = (tt - lastUpdateTime) / 1000000.0; // Convert microseconds to seconds
    lastUpdateTime = tt;
    if (dt > 1) {
        return getCurrentPose(); // If the time difference is too large, return the last known pose
    }
    double leftDist = DLeft;
    double rightDist = DRight;
    double ds = ((leftDist - lastLeftDistance) + (rightDist - lastRightDistance))/2.0;
    double dturn = ((rightDist - lastRightDistance) - (leftDist - lastLeftDistance))/ROBOT_WIDTH;
    double newHeading = (currentPose.getHeading() + dturn);
    { // Fuse with IMU heading
        double diff = fmod(headingRad-newHeading, 2.0*M_PI);
        if (diff < 0.0f) { diff += 2.0*M_PI;}
        if (diff > M_PI) { diff -= 2.0*M_PI;}
        newHeading += diff*IMU_ALPHA;  
    // printf("apriori:%f, IMU: %f, diff: %f \n", newHeading*180.0/M_PI, headingRad*180.0/M_PI, diff*180.0/M_PI);
    }
    //keep heading within [-pi, pi]
    if (newHeading < -M_PI) {
        newHeading += 2 * M_PI;
    } else if (newHeading > M_PI) {
        newHeading -= 2 * M_PI;
    }
    currentPose = Pose2d(
        currentPose.getX() + ds * cos(currentPose.getHeading()),
        currentPose.getY() + ds * sin(currentPose.getHeading()),
        newHeading
    ); 

    Matrix3d dP;
    find_dP(currentPose.getHeading(), P, ds, dt, dP);
    P += dP;
    lastLeftDistance = leftDist;
    lastRightDistance = rightDist;

    //char buf[96];
    //currentPose.toString(buf, sizeof(buf));
    //Telemetry::publishData("odometry/pose", buf);

    return currentPose;
}



// int main() {

//     // MATLAB: pose = [waypoints(1,1); waypoints(1,2); pi/2];
//     Vector3d hat;
//     hat << first_waypoint(0), first_waypoint(1), M_PI / 2.0;

//     // MATLAB: P = 0.001*eye(3);
//     Matrix3d P = 0.001 * Matrix3d::Identity();

//     // --- Main Loop (EKF Simulation) ---
//     std::cout << "Starting EKF simulation for t=0 to t=" << T_end << "...\n";

//     for (double t = 0.0; t < T_end + 1e-9; t += dt) {
//         // MATLAB: u = [0.05; 0.01*(1+sin(2*pi/10))];
//         Vector2d u;
//         u << 0.05, 0.01 * (1.0 + std::sin(2.0 * M_PI / 10.0));

//         // --- 1. True Car Dynamics ---
//         // MATLAB: pose = pose + car(pose,u)*dt;
//         pose += car(pose, u) * dt;

//         // --- 2. EKF Prediction Step ---
//         // MATLAB: Pdot = find_Pdot(hat, P, u);
//         Vector3d hatdot;
//         Matrix3d Pdot;
//         find_Pdot(hat, P, u, Pdot);
//         hatdot << u(0) * std::cos(hat(2)), u(0) * std::sin(hat(2)), u(1);

//         // MATLAB: hat = hat + hatdot*dt;
//         hat += hatdot * dt;

//         // MATLAB: P = P + Pdot*dt;
//         P += Pdot * dt;
        
//         // --- 3. EKF Update Step (Periodic Camera Update) ---
//         // MATLAB: if rem(k,10)==0 % camera update
//         if (k % 10 == 0) {
//             Vector2d pos_cam = pose.head<2>() + cam_n * pos_cam_noise;
//             // MATLAB: [hat, P] = cam_update(hat, P, pos_cam);
//             cam_update(hat, P, pos_cam);
//         }
//         // Increment counter
//         k++;
//     }
//     return 0;
// }

// MATLAB: function Pdot = find_Pdot(hat, P, u)
void find_dP(double theta_hat, const Matrix3d& P, double ds, double dt,
             Matrix3d& dP) {
    
    // MATLAB: A = [0 0 -sin(hat(3))*u(1); 0 0 cos(hat(3))*u(1); 0 0 0];
    // This is the Jacobian A (or F_k) of the dynamics f w.r.t the state x
    Matrix3d A = Matrix3d::Zero();
    A(0, 2) = -std::sin(theta_hat) * ds; // u(1) in MATLAB is u(0) in C++
    A(1, 2) = std::cos(theta_hat) * ds;  // u(1) in MATLAB is u(0) in C++

    // MATLAB: Q = diag([1e-4, 1e-4, 2e-4]);
    // Process noise covariance matrix
    Matrix3d Q = Matrix3d::Zero();
    Q(0, 0) = 1e-4;
    Q(1, 1) = 1e-4;
    Q(2, 2) = 2e-4;

    // EKF Prediction of Covariance (Pdot = P*A' + A*P + Q)
    // MATLAB: Pdot = P*A'+A*P + Q;
    dP = P * A.transpose() + A * P + Q*dt;
}

// MATLAB: function [hat,P] = cam_update(hat, P, pos_cam)
Pose2d Odometry::cam_update(Pose2d pose_hat, const Vector2d& pos_cam) {
    // MATLAB: R = (0.1)^2*eye(2);
    // Observation noise covariance matrix R
    Vector3d hat;
    Vector2d pos_cam2 = pos_cam;
    // pos_cam2[1] += 0.10; // Simulate slight camera bias in y
    hat << pose_hat.getX(), pose_hat.getY(), pose_hat.getHeading();
    const double cam_noise_sq = 0.1 * 0.1;
    Matrix2d R = cam_noise_sq * Matrix2d::Identity();

    // --- Calculate Kalman Gain (K) ---
    // S = C*P*C' + R (Innovation Covariance)
    Matrix2d S = C_mat * P * C_mat.transpose() + R;

    // MATLAB: K = P*C'*inv(C*P*C'+R);
    // K = P*C'*inv(S)
    Eigen::Matrix<double, 3, 2> K = P * C_mat.transpose() * S.inverse();

    // --- State Update ---
    // MATLAB: hat = hat + K*(pos_cam - hat(1:2));
    // pos_cam - hat(1:2) is the innovation (residual)
    Vector3d dhat = K * (pos_cam2 - hat.head<2>()); // hat.head<2>() is hat(0) and hat(1)

    // --- Covariance Update ---
    // P = P - K*C*P (Joseph Form approximation/simplification)
    // MATLAB: P = P - K*C*P;
    P = P - K * C_mat * P;
    
    // Ensure P remains symmetric (optional, but good practice for EKF)
    P = (P + P.transpose()) / 2.0; 

    currentPose = Pose2d(
        currentPose.getX() + dhat(0),
        currentPose.getY() + dhat(1),
        currentPose.getHeading() + dhat(2)
    );
    printf("Camera Update - Pose - X: %f, Y: %f, H: %f\n", currentPose.getX(), currentPose.getY(), currentPose.getHeading() * 180 / M_PI);
    return currentPose;
}
//find_package(Eigen3 REQUIRED)
//target_include_directories(your_target PRIVATE ${EIGEN3_INCLUDE_DIR})