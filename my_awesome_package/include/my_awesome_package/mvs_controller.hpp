#ifndef HIK_CAMERA_MVS_CONTROLLER_HPP
#define HIK_CAMERA_MVS_CONTROLLER_HPP

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <MvCameraControl.h>
#include <vector>
#include <memory>
#include <functional>
#include <atomic>
#include <thread>
#include <mutex>

namespace hik_camera
{

class MVSCameraController
{
public:
    using ImageCallback = std::function<void(const sensor_msgs::msg::Image&)>;
    using ErrorCallback = std::function<void(const std::string&)>;

    MVSCameraController();
    ~MVSCameraController();

    // 相机连接管理
    bool connectByIP(const std::string& ip_address);
    bool connectBySerial(const std::string& serial_number);
    bool disconnect();
    bool isConnected() const;

    // 图像采集控制
    bool startStreaming();
    bool stopStreaming();
    bool isStreaming() const;

    // 参数设置
    bool setExposureTime(double exposure_us);
    bool setGain(double gain);
    bool setFrameRate(double frame_rate);
    bool setPixelFormat(const std::string& pixel_format);
    
    // 参数获取
    double getExposureTime();
    double getGain();
    double getFrameRate();
    std::string getPixelFormat();

    // 回调函数设置
    void setImageCallback(ImageCallback callback) { image_callback_ = callback; }
    void setErrorCallback(ErrorCallback callback) { error_callback_ = callback; }

    // 设备发现
    static std::vector<MV_CC_DEVICE_INFO> discoverDevices();

private:
    void* camera_handle_;
    std::atomic<bool> is_connected_;
    std::atomic<bool> is_streaming_;
    std::thread stream_thread_;
    mutable std::mutex camera_mutex_;

    ImageCallback image_callback_;
    ErrorCallback error_callback_;

    void streamWorker();
    bool convertToROSImage(const MV_FRAME_OUT& frame, sensor_msgs::msg::Image& image);
    std::string pixelFormatToString(int pixel_format);
    int stringToPixelFormat(const std::string& pixel_format_str);
    void handleError(const std::string& context, int error_code);
};

} // namespace hik_camera

#endif // HIK_CAMERA_MVS_CONTROLLER_HPP
