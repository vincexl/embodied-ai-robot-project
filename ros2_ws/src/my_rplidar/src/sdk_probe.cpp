#include <cstdio>
#include <cstdlib>
#include <string>
#include "sl_lidar.h"
#include "sl_lidar_driver.h"


using namespace sl;

int main(int argc, char **argv) {
    if (argc < 4) {
        std::printf("usage: sdk_probe serial <port> <baud> | sdk_probe tcp <ip> <port>\n");
        return 1;
    }

    const std::string kind = argv[1];
    
    // 1. A driver object and a channel (how the bytes travel)
    ILidarDriver *drv = *createLidarDriver();
    IChannel *channel = (kind =="tcp")
        ? *createTcpChannel(argv[2], std::atoi(argv[3]))
        : *createSerialPortChannel(argv[2], std::atoi(argv[3]));


    if (SL_IS_FAIL(drv->connect(channel))) {
        std::printf("connect failed\n");
        return 1;
    }

    sl_lidar_response_device_info_t info;
    if (SL_IS_FAIL(drv->getDeviceInfo(info))) {
        std::printf("no reply to GET_INFO: check port, baud rate and power\n");
        return 1;
    }

    std::printf("model 0x%02X firmware %d.%02d hardware %d\n", info.model, info.firmware_version>>8, info.firmware_version & 0xFF, info.hardware_version);

    sl_lidar_response_device_health_t health;
    drv->getHealth(health);
    std::printf("health status %d (0 = OK)\n", health.status);

    // 3. Spin up and start the lidar's typical scan mode
    drv->setMotorSpeed();
    LidarScanMode mode;
    drv->startScan(false, true, 0, &mode);

    std::printf("scan mode %s: %.1f kHz, max range %.1f m\n",
        mode.scan_mode, 1000.0 / mode.us_per_sample, mode.max_distance);
        
}