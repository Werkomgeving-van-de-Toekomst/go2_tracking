/**
 * @file uwb_tracker.cpp
 * @brief Track and follow UWB tag using robot motion control
 * @date 2025-02-20
 *
 * This controller reads UWB data and sends velocity commands
 * to make the robot follow the UWB tag using SportClient.
 */

#include <iostream>
#include <string>
#include <unistd.h>
#include <cmath>
#include <chrono>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/robot/go2/sport/sport_client.hpp>
#include <unitree/robot/go2/obstacles_avoid/obstacles_avoid_client.hpp>
#include <unitree/idl/go2/UwbState_.hpp>

#define TOPIC_UWBSTATE "rt/uwbstate"

using namespace unitree::robot;

// Tracking configuration
struct TrackingConfig {
    double target_distance;      // Desired distance to tag (meters)
    double distance_tolerance;   // Acceptable distance error (meters)
    double max_linear_speed;     // Maximum forward/backward speed
    double max_angular_speed;    // Maximum rotation speed (rad/s)
    double linear_kp;            // Proportional gain for distance
    double angular_kp;           // Proportional gain for angle
    double data_timeout_ms;      // Timeout for UWB data (milliseconds)
};

// Global state
unitree_go::msg::dds_::UwbState_ g_uwb_state;
bool g_uwb_updated = false;
std::chrono::steady_clock::time_point g_last_update;
TrackingConfig g_config;

void UwbStateHandler(const void* message)
{
    g_uwb_state = *(unitree_go::msg::dds_::UwbState_*)message;
    g_uwb_updated = true;
    g_last_update = std::chrono::steady_clock::now();
}

void InitConfig()
{
    // Default tracking parameters
    g_config.target_distance = 1.0;      // 1.0 meters from tag
    g_config.distance_tolerance = 0.2;   // +/- 20cm tolerance
    g_config.max_linear_speed = 0.3;     // 0.3 m/s max
    g_config.max_angular_speed = 0.5;    // 0.5 rad/s max rotation
    g_config.linear_kp = 0.3;            // Linear velocity proportional gain
    g_config.angular_kp = 0.8;           // Angular velocity proportional gain
    g_config.data_timeout_ms = 500;      // Stop if no data for 500ms
}

// Convert spherical to cartesian coordinates relative to robot
void SphericalToCartesian(double azimuth, double elevation, double distance,
                          double& x, double& y, double& z)
{
    // azimuth: angle in XY plane from forward direction
    // elevation: angle from XY plane (up/down)
    // distance: straight line distance

    double cos_elev = cos(elevation);
    x = distance * cos_elev * cos(azimuth);  // Forward
    y = distance * cos_elev * sin(azimuth);  // Left
    z = distance * sin(elevation);           // Up
}

// Calculate velocity commands to track the tag
void CalculateTrackingCommand(double& vx, double& vy, double& vyaw)
{
    double distance = g_uwb_state.distance_est();
    double azimuth = g_uwb_state.orientation_est();
    double elevation = g_uwb_state.pitch_est();

    // Convert to cartesian
    double tag_x, tag_y, tag_z;
    SphericalToCartesian(azimuth, elevation, distance, tag_x, tag_y, tag_z);

    // Calculate distance error
    double distance_error = distance - g_config.target_distance;

    // Calculate angle to tag (relative to robot forward)
    double angle_to_tag = atan2(tag_y, tag_x);

    // Linear velocity: move forward/backward based on distance
    if (fabs(distance_error) > g_config.distance_tolerance) {
        vx = g_config.linear_kp * distance_error;
        // Clamp to max speed
        vx = std::max(-g_config.max_linear_speed, std::min(g_config.max_linear_speed, vx));
    } else {
        vx = 0.0;
    }

    // Lateral velocity: small strafe to center on tag
    vy = 0.1 * tag_y;
    vy = std::max(-g_config.max_linear_speed, std::min(g_config.max_linear_speed, vy));

    // Angular velocity: rotate to face the tag
    vyaw = g_config.angular_kp * angle_to_tag;
    vyaw = std::max(-g_config.max_angular_speed, std::min(g_config.max_angular_speed, vyaw));

    // Debug output
    std::cout << "Tag position: x=" << tag_x << " y=" << tag_y << " z=" << tag_z << std::endl;
    std::cout << "Distance: " << distance << " m (error: " << distance_error << " m)" << std::endl;
    std::cout << "Angle to tag: " << (angle_to_tag * 180 / M_PI) << " deg" << std::endl;
    std::cout << "Command: vx=" << vx << " vy=" << vy << " vyaw=" << vyaw << std::endl;
}

bool IsDataTimeout()
{
    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - g_last_update).count();
    return elapsed > g_config.data_timeout_ms;
}

int main(int argc, char **argv)
{
    if (argc < 2)
    {
        std::cout << "Usage: " << argv[0] << " <networkInterface> [--auto]" << std::endl;
        std::cout << "Options:" << std::endl;
        std::cout << "  --auto    Start tracking immediately (don't wait for app)" << std::endl;
        std::cout << std::endl;
        std::cout << "Example: " << argv[0] << " eno1 --auto" << std::endl;
        return -1;
    }

    // Check for --auto flag
    bool auto_start = false;
    if (argc >= 3 && std::string(argv[2]) == "--auto") {
        auto_start = true;
    }

    std::cout << "======================================" << std::endl;
    std::cout << "       UWB Tag Tracker Controller     " << std::endl;
    std::cout << "======================================" << std::endl;
    std::cout << "Target distance: " << 1.0 << " m" << std::endl;
    std::cout << "Max speed: " << 0.3 << " m/s" << std::endl;
    std::cout << "Data timeout: " << 500 << " ms" << std::endl;
    std::cout << "Obstacle avoidance: ENABLED (ObstaclesAvoidClient)" << std::endl;
    std::cout << "Mode: " << (auto_start ? "AUTO (no app needed)" : "APP controlled") << std::endl;
    std::cout << "Press Ctrl+C to stop" << std::endl;
    std::cout << "======================================" << std::endl << std::endl;

    // Initialize configuration
    InitConfig();

    // Initialize DDS channel
    unitree::robot::ChannelFactory::Instance()->Init(0, argv[1]);

    // Create subscriber for UWB state
    ChannelSubscriber<unitree_go::msg::dds_::UwbState_> uwb_suber(TOPIC_UWBSTATE);
    uwb_suber.InitChannel(UwbStateHandler, 1);

    // Create SportClient for robot motion control
    unitree::robot::go2::SportClient sport_client;
    sport_client.SetTimeout(10.0f);  // 10 second timeout
    sport_client.Init();

    // Create ObstaclesAvoidClient for obstacle avoidance
    unitree::robot::go2::ObstaclesAvoidClient obstacle_client;
    obstacle_client.SetTimeout(10.0f);
    obstacle_client.Init();

    // Wait for robot to be ready
    std::cout << "Connecting to robot..." << std::endl;
    sleep(1);

    // Put robot in recovery stand mode (allows movement commands)
    std::cout << "Setting robot to recovery stand mode..." << std::endl;
    int32_t ret = sport_client.RecoveryStand();
    if (ret != 0) {
        std::cout << "Warning: RecoveryStand returned " << ret << std::endl;
    }
    sleep(2);  // Wait longer for robot to stabilize

    // Enable obstacle avoidance using official ObstaclesAvoidClient
    std::cout << "Enabling obstacle avoidance (ObstaclesAvoidClient)..." << std::endl;
    ret = obstacle_client.SwitchSet(true);
    if (ret != 0) {
        std::cout << "Warning: ObstaclesAvoidClient::SwitchSet returned " << ret << std::endl;
    }

    // Enable API control (required for Move commands to work)
    ret = obstacle_client.UseRemoteCommandFromApi(true);
    if (ret != 0) {
        std::cout << "Warning: UseRemoteCommandFromApi returned " << ret << std::endl;
    }
    sleep(1);

    std::cout << "Starting tracking loop..." << std::endl;
    if (auto_start) {
        std::cout << "Auto mode: Tracking starts immediately when UWB data received." << std::endl;
    } else {
        std::cout << "Enable tracking from the Unitree Go App to begin." << std::endl;
    }
    std::cout << std::endl;

    // Control loop
    bool was_tracking = false;
    bool first_data = true;

    while(true)
    {
        usleep(20000);  // 20ms = 50Hz control loop

        // Check for data timeout - safety feature
        if (g_uwb_updated && IsDataTimeout()) {
            std::cout << "[SAFETY] UWB data timeout - stopping robot" << std::endl;
            sport_client.StopMove();
            g_uwb_updated = false;
            was_tracking = false;
            first_data = true;
            continue;
        }

        if (!g_uwb_updated) {
            continue;
        }

        // First data received
        if (first_data) {
            std::cout << "[UWB] Data received - tag distance: " << g_uwb_state.distance_est() << " m" << std::endl;
            first_data = false;
        }

        // Check if tracking should be enabled
        bool tracking_enabled;
        if (auto_start) {
            // Auto mode: always track when we have valid UWB data
            tracking_enabled = true;
        } else {
            // App mode: check the enabled_from_app flag
            tracking_enabled = (g_uwb_state.enabled_from_app() == 1);
        }

        if (!tracking_enabled) {
            if (was_tracking) {
                std::cout << "[STOP] Tracking disabled - stopping robot" << std::endl;
                sport_client.StopMove();
                was_tracking = false;
            }
            continue;
        }

        // Tracking is enabled
        if (!was_tracking) {
            std::cout << "[START] Tracking enabled!" << std::endl;
            was_tracking = true;
        }

        // Calculate tracking command
        double vx, vy, vyaw;
        CalculateTrackingCommand(vx, vy, vyaw);

        // Send move command with obstacle avoidance
        ret = obstacle_client.Move((float)vx, (float)vy, (float)vyaw);

        if (ret != 0) {
            std::cout << "[ERROR] Move command failed: " << ret << std::endl;
        } else {
            std::cout << "[OK] vx=" << vx << " vy=" << vy << " vyaw=" << vyaw << std::endl;
        }

        std::cout << "---" << std::endl;

        g_uwb_updated = false;
    }

    // Cleanup (unreachable in this example but good practice)
    sport_client.StopMove();

    return 0;
}
