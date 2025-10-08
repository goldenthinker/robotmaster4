#include "hik_camera/mvs_controller.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sstream>
#include <chrono>

namespace hik_camera
{

MVSCameraController::MVSCameraController()
    : camera_handle_(nullptr)
    , is_connected_(false)
    , is_streaming_(false)
{
}

MVSCameraController::~MVSCameraController()
{
    stopStreaming();
    disconnect();
}

bool MVSCameraController::connectByIP(const std::string& ip_address)
{
    std::lock_guard<std::mutex> lock(camera_mutex_);
    
    if (is_connected_) {
        disconnect();
    }

    MV_CC_DEVICE_INFO_LIST device_list;
    memset(&device_list, 0, sizeof(MV_CC_DEVICE_INFO_LIST));
    
    int ret = MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &device_list);
    if (ret != MV_OK) {
        handleError("Failed to enumerate devices", ret);
        return false;
    }

    for (unsigned int i = 0; i < device_list.nDeviceNum; i++) {
        MV_CC_DEVICE_INFO* device_info = device_list.pDeviceInfo[i];
        
        if (device_info->nTLayerType == MV_GIGE_DEVICE) {
            // 检查IP地址匹配
            char* current_ip = device_info->SpecialInfo.stGigEInfo.chCurrentIp;
            if (std::string(current_ip) == ip_address) {
                ret = MV_CC_CreateHandle(&camera_handle_, device_info);
                if (ret != MV_OK) {
                    handleError("Failed to create handle", ret);
                    return false;
                }
                
                ret = MV_CC_OpenDevice(camera_handle_);
                if (ret != MV_OK) {
                    handleError("Failed to open device", ret);
                    MV_CC_DestroyHandle(camera_handle_);
                    camera_handle_ = nullptr;
                    return false;
                }
                
                is_connected_ = true;
                return true;
            }
        }
    }
    
    if (error_callback_) {
        error_callback_("No camera found with IP: " + ip_address);
    }
    return false;
}

bool MVSCameraController::connectBySerial(const std::string& serial_number)
{
    std::lock_guard<std::mutex> lock(camera_mutex_);
    
    if (is_connected_) {
        disconnect();
    }

    MV_CC_DEVICE_INFO_LIST device_list;
    memset(&device_list, 0, sizeof(MV_CC_DEVICE_INFO_LIST));
    
    int ret = MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &device_list);
    if (ret != MV_OK) {
        handleError("Failed to enumerate devices", ret);
        return false;
    }

    for (unsigned int i = 0; i < device_list.nDeviceNum; i++) {
        MV_CC_DEVICE_INFO* device_info = device_list.pDeviceInfo[i];
        std::string current_serial;
        
        if (device_info->nTLayerType == MV_GIGE_DEVICE) {
            current_serial = std::string(device_info->SpecialInfo.stGigEInfo.chSerialNumber);
        } else if (device_info->nTLayerType == MV_USB_DEVICE) {
            current_serial = std::string(device_info->SpecialInfo.stUsb3VInfo.chSerialNumber);
        }
        
        if (current_serial == serial_number) {
            ret = MV_CC_CreateHandle(&camera_handle_, device_info);
            if (ret != MV_OK) {
                handleError("Failed to create handle", ret);
                return false;
            }
            
            ret = MV_CC_OpenDevice(camera_handle_);
            if (ret != MV_OK) {
                handleError("Failed to open device", ret);
                MV_CC_DestroyHandle(camera_handle_);
                camera_handle_ = nullptr;
                return false;
            }
            
            is_connected_ = true;
            return true;
        }
    }
    
    if (error_callback_) {
        error_callback_("No camera found with serial number: " + serial_number);
    }
    return false;
}

bool MVSCameraController::disconnect()
{
    std::lock_guard<std::mutex> lock(camera_mutex_);
    
    if (!is_connected_) {
        return true;
    }

    stopStreaming();

    if (camera_handle_) {
        MV_CC_CloseDevice(camera_handle_);
        MV_CC_DestroyHandle(camera_handle_);
        camera_handle_ = nullptr;
    }
    
    is_connected_ = false;
    return true;
}

bool MVSCameraController::startStreaming()
{
    std::lock_guard<std::mutex> lock(camera_mutex_);
    
    if (!is_connected_) {
        if (error_callback_) {
            error_callback_("Cannot start streaming: camera not connected");
        }
        return false;
    }

    if (is_streaming_) {
        return true;
    }

    int ret = MV_CC_StartGrabbing(camera_handle_);
    if (ret != MV_OK) {
        handleError("Failed to start grabbing", ret);
        return false;
    }

    is_streaming_ = true;
    stream_thread_ = std::thread(&MVSCameraController::streamWorker, this);
    
    return true;
}

bool MVSCameraController::stopStreaming()
{
    {
        std::lock_guard<std::mutex> lock(camera_mutex_);
        if (!is_streaming_) {
            return true;
        }
        is_streaming_ = false;
    }

    if (stream_thread_.joinable()) {
        stream_thread_.join();
    }

    if (is_connected_ && camera_handle_) {
        MV_CC_StopGrabbing(camera_handle_);
    }
    
    return true;
}

void MVSCameraController::streamWorker()
{
    MV_FRAME_OUT frame_out;
    memset(&frame_out, 0, sizeof(MV_FRAME_OUT));
    
    while (is_streaming_) {
        int ret = MV_CC_GetImageBuffer(camera_handle_, &frame_out, 1000);
        if (ret == MV_OK) {
            sensor_msgs::msg::Image image;
            if (convertToROSImage(frame_out, image)) {
                if (image_callback_) {
                    image_callback_(image);
                }
            }
            MV_CC_FreeImageBuffer(camera_handle_, &frame_out);
        } else if (ret != MV_E_CALL_ORDER) {
            if (error_callback_) {
                error_callback_("Failed to get image buffer: error code " + std::to_string(ret));
            }
        }
    }
}

bool MVSCameraController::convertToROSImage(const MV_FRAME_OUT& frame, sensor_msgs::msg::Image& image)
{
    image.header.stamp = rclcpp::Clock().now();
    image.header.frame_id = "camera_optical_frame";
    image.height = frame.stFrameInfo.nHeight;
    image.width = frame.stFrameInfo.nWidth;
    image.step = frame.stFrameInfo.nWidth * (frame.stFrameInfo.enPixelType == PixelType_Gvsp_Mono8 ? 1 : 3);
    
    // 设置编码格式
    switch (frame.stFrameInfo.enPixelType) {
        case PixelType_Gvsp_Mono8:
            image.encoding = "mono8";
            break;
        case PixelType_Gvsp_RGB8_Packed:
            image.encoding = "rgb8";
            break;
        case PixelType_Gvsp_BGR8_Packed:
            image.encoding = "bgr8";
            break;
        default:
            if (error_callback_) {
                error_callback_("Unsupported pixel format: " + std::to_string(frame.stFrameInfo.enPixelType));
            }
            return false;
    }
    
    // 复制图像数据
    image.data.resize(frame.stFrameInfo.nFrameLen);
    memcpy(image.data.data(), frame.pBufAddr, frame.stFrameInfo.nFrameLen);
    
    return true;
}

bool MVSCameraController::setExposureTime(double exposure_us)
{
    std::lock_guard<std::mutex> lock(camera_mutex_);
    if (!is_connected_) return false;
    
    int ret = MV_CC_SetFloatValue(camera_handle_, "ExposureTime", exposure_us);
    if (ret != MV_OK) {
        handleError("Failed to set exposure time", ret);
        return false;
    }
    return true;
}

bool MVSCameraController::setGain(double gain)
{
    std::lock_guard<std::mutex> lock(camera_mutex_);
    if (!is_connected_) return false;
    
    int ret = MV_CC_SetFloatValue(camera_handle_, "Gain", gain);
    if (ret != MV_OK) {
        handleError("Failed to set gain", ret);
        return false;
    }
    return true;
}

bool MVSCameraController::setFrameRate(double frame_rate)
{
    std::lock_guard<std::mutex> lock(camera_mutex_);
    if (!is_connected_) return false;
    
    int ret = MV_CC_SetFloatValue(camera_handle_, "AcquisitionFrameRate", frame_rate);
    if (ret != MV_OK) {
        handleError("Failed to set frame rate", ret);
        return false;
    }
    return true;
}

bool MVSCameraController::setPixelFormat(const std::string& pixel_format)
{
    std::lock_guard<std::mutex> lock(camera_mutex_);
    if (!is_connected_) return false;
    
    int format = stringToPixelFormat(pixel_format);
    if (format == -1) {
        if (error_callback_) {
            error_callback_("Unsupported pixel format: " + pixel_format);
        }
        return false;
    }
    
    int ret = MV_CC_SetEnumValue(camera_handle_, "PixelFormat", format);
    if (ret != MV_OK) {
        handleError("Failed to set pixel format", ret);
        return false;
    }
    return true;
}

double MVSCameraController::getExposureTime()
{
    std::lock_guard<std::mutex> lock(camera_mutex_);
    if (!is_connected_) return 0.0;
    
    MVCC_FLOATVALUE value;
    memset(&value, 0, sizeof(MVCC_FLOATVALUE));
    
    int ret = MV_CC_GetFloatValue(camera_handle_, "ExposureTime", &value);
    if (ret == MV_OK) {
        return value.fCurValue;
    }
    return 0.0;
}

double MVSCameraController::getGain()
{
    std::lock_guard<std::mutex> lock(camera_mutex_);
    if (!is_connected_) return 0.0;
    
    MVCC_FLOATVALUE value;
    memset(&value, 0, sizeof(MVCC_FLOATVALUE));
    
    int ret = MV_CC_GetFloatValue(camera_handle_, "Gain", &value);
    if (ret == MV_OK) {
        return value.fCurValue;
    }
    return 0.0;
}

double MVSCameraController::getFrameRate()
{
    std::lock_guard<std::mutex> lock(camera_mutex_);
    if (!is_connected_) return 0.0;
    
    MVCC_FLOATVALUE value;
    memset(&value, 0, sizeof(MVCC_FLOATVALUE));
    
    int ret = MV_CC_GetFloatValue(camera_handle_, "AcquisitionFrameRate", &value);
    if (ret == MV_OK) {
        return value.fCurValue;
    }
    return 0.0;
}

std::string MVSCameraController::getPixelFormat()
{
    std::lock_guard<std::mutex> lock(camera_mutex_);
    if (!is_connected_) return "";
    
    MVCC_ENUMVALUE value;
    memset(&value, 0, sizeof(MVCC_ENUMVALUE));
    
    int ret = MV_CC_GetEnumValue(camera_handle_, "PixelFormat", &value);
    if (ret == MV_OK) {
        return pixelFormatToString(value.nCurValue);
    }
    return "";
}

std::vector<MV_CC_DEVICE_INFO> MVSCameraController::discoverDevices()
{
    std::vector<MV_CC_DEVICE_INFO> devices;
    
    MV_CC_DEVICE_INFO_LIST device_list;
    memset(&device_list, 0, sizeof(MV_CC_DEVICE_INFO_LIST));
    
    int ret = MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &device_list);
    if (ret == MV_OK) {
        for (unsigned int i = 0; i < device_list.nDeviceNum; i++) {
            devices.push_back(*device_list.pDeviceInfo[i]);
        }
    }
    
    return devices;
}

void MVSCameraController::handleError(const std::string& context, int error_code)
{
    std::string error_msg = context + ", error code: " + std::to_string(error_code);
    if (error_callback_) {
        error_callback_(error_msg);
    }
}

std::string MVSCameraController::pixelFormatToString(int pixel_format)
{
    switch (pixel_format) {
        case PixelType_Gvsp_Mono8: return "Mono8";
        case PixelType_Gvsp_RGB8_Packed: return "RGB8";
        case PixelType_Gvsp_BGR8_Packed: return "BGR8";
        default: return "Unknown";
    }
}

int MVSCameraController::stringToPixelFormat(const std::string& pixel_format_str)
{
    if (pixel_format_str == "Mono8") return PixelType_Gvsp_Mono8;
    if (pixel_format_str == "RGB8") return PixelType_Gvsp_RGB8_Packed;
    if (pixel_format_str == "BGR8") return PixelType_Gvsp_BGR8_Packed;
    return -1;
}

bool MVSCameraController::isConnected() const
{
    return is_connected_;
}

bool MVSCameraController::isStreaming() const
{
    return is_streaming_;
}

} // namespace hik_camera
