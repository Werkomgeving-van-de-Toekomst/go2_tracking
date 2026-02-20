/**
 * @file uwb_subscriber.cpp
 * @brief Subscribe to UWB state data from DDS topic "rt/uwbstate"
 * @date 2025-02-20
 */

#include <iostream>
#include <unistd.h>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/idl/go2/UwbState_.hpp>

#define TOPIC_UWBSTATE "rt/uwbstate"

using namespace unitree::robot;

void UwbStateHandler(const void* message)
{
    unitree_go::msg::dds_::UwbState_ uwbstate = *(unitree_go::msg::dds_::UwbState_*)message;

    std::cout << "=== UWB State ===" << std::endl;
    std::cout << "Position (spherical):" << std::endl;
    std::cout << "  orientation_est (azimuth): " << uwbstate.orientation_est() << " rad" << std::endl;
    std::cout << "  pitch_est (elevation):     " << uwbstate.pitch_est() << " rad" << std::endl;
    std::cout << "  distance_est:              " << uwbstate.distance_est() << " m" << std::endl;
    std::cout << "  yaw_est:                   " << uwbstate.yaw_est() << " rad" << std::endl;

    std::cout << "Tag IMU:" << std::endl;
    std::cout << "  roll:  " << uwbstate.tag_roll() << " rad" << std::endl;
    std::cout << "  pitch: " << uwbstate.tag_pitch() << " rad" << std::endl;
    std::cout << "  yaw:   " << uwbstate.tag_yaw() << " rad" << std::endl;

    std::cout << "Robot IMU:" << std::endl;
    std::cout << "  roll:  " << uwbstate.base_roll() << " rad" << std::endl;
    std::cout << "  pitch: " << uwbstate.base_pitch() << " rad" << std::endl;
    std::cout << "  yaw:   " << uwbstate.base_yaw() << " rad" << std::endl;

    std::cout << "Joystick:" << std::endl;
    std::cout << "  x: " << uwbstate.joystick()[0] << std::endl;
    std::cout << "  y: " << uwbstate.joystick()[1] << std::endl;

    std::cout << "Status:" << std::endl;
    std::cout << "  mode: " << (int)uwbstate.joy_mode() << std::endl;
    std::cout << "  tracking enabled: " << (int)uwbstate.enabled_from_app() << std::endl;
    std::cout << std::endl;
}

int main(int argc, char **argv)
{
    if (argc < 2)
    {
        std::cout << "Usage: " << argv[0] << " <networkInterface>" << std::endl;
        std::cout << "Example: " << argv[0] << " eno1" << std::endl;
        return -1;
    }

    std::cout << "Starting UWB Subscriber on interface: " << argv[1] << std::endl;
    std::cout << "Press Ctrl+C to exit" << std::endl << std::endl;

    // Initialize DDS channel
    unitree::robot::ChannelFactory::Instance()->Init(0, argv[1]);

    // Create subscriber
    ChannelSubscriber<unitree_go::msg::dds_::UwbState_> suber(TOPIC_UWBSTATE);
    suber.InitChannel(UwbStateHandler);

    // Keep running
    while(true)
    {
        usleep(500000); // 500ms
    }

    return 0;
}
