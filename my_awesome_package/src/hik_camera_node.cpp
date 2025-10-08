#include "hik_camera/hik_camera_node.hpp"
#include <rclcpp_components/register_node_macro.hpp>

namespace hik_camera
{

HikCameraNode::HikCameraNode(const rclcpp::NodeOptions& options)
    : Node("hik_camera_node", options)
    , camera_connected_(false)
    , frame_count_(0)
{
    // 声明参数
    declareParameters();
    
    // 初始化相机控制器
    initializeCameraController();
    
    // 设置图像传输
    image_transport_ = std::make_shared<image_transport::ImageTransport>(shared_from_this());
    
    // 初始化相机信息管理器
    camera_info_manager_ = std::make_shared<camera_info_manager::CameraInfoManager>(this, camera_name_);
    if (!camera_info_url_.empty()) {
        camera_info_manager_->loadCameraInfo(camera_info_url_);
    }
    
    // 创建相机发布器
    camera_pub_ = image_transport_->advertiseCamera("image_raw", 10);
    
    // 设置诊断
    setupDiagnostics();
    
    // 设置服务
    setupServices();
    
    // 启动重连定时器
    if (auto_reconnect_) {
        reconnect_timer_ = this->create_wall_timer(
            std::chrono::duration<double>(reconnect_interval_),
            std::bind(&HikCameraNode::reconnectTimerCallback, this));
    }
    
    // 启动参数更新定时器
    param_update_timer_ = this->create_wall_timer(
        std::chrono::seconds(1),
        std::bind(&HikCameraNode::paramUpdateTimerCallback, this));
    
    RCLCPP_INFO(this->get_logger(), "HikCamera node initialized");
}

HikCameraNode::~HikCameraNode()
{
    if (camera_controller_) {
        camera_controller_->disconnect();
    }
}

void HikCameraNode::declareParameters()
{
    // 连接参数
    this->declare_parameter<std::string>("camera_ip", "");
    this->declare_parameter<std::string>("camera_serial", "");
    this->declare_parameter<std::string>("camera_name", "hik_camera");
    this->declare_parameter<std::string>("camera_info_url", "");
    this->declare_parameter<bool>("auto_reconnect", true);
    this->declare_parameter<double>("reconnect_interval", 5.0);
    
    // 相机参数
    this->declare_parameter<double>("exposure_time", 10000.0);
    this->declare_parameter<double>("gain", 0.0);
    this->declare_parameter<double>("frame_rate", 30.0);
    this->declare_parameter<std::string>("pixel_format", "Mono8");
    
    // 获取参数值
    camera_ip_ = this->get_parameter("camera_ip").as_string();
    camera_serial_ = this->get_parameter("camera_serial").as_string();
    camera_name_ = this->get_parameter("camera_name").as_string();
    camera_info_url_ = this->get_parameter("camera_info_url").as_string();
    auto_reconnect_ = this->get_parameter("auto_reconnect").as_bool();
    reconnect_interval_ = this->get_parameter("reconnect_interval").as_double();
}

void HikCameraNode::initializeCameraController()
{
    camera_controller_ = std::make_unique<MVSCameraController>();
    
    // 设置回调函数
    camera_controller_->setImageCallback(
        std::bind(&HikCameraNode::imageCallback, this, std::placeholders::_1));
    camera_controller_->setErrorCallback(
        std::bind(&HikCameraNode::errorCallback, this, std::placeholders::_1));
    
    // 尝试连接相机
    bool connected = false;
    if (!camera_ip_.empty()) {
        RCLCPP_INFO(this->get_logger(), "Attempting to connect to camera by IP: %s", camera_ip_.c_str());
        connected = camera_controller_->connectByIP(camera_ip_);
    } else if (!camera_serial_.empty()) {
        RCLCPP_INFO(this->get_logger(), "Attempting to connect to camera by serial: %s", camera_serial_.c_str());
        connected = camera_controller_->connectBySerial(camera_serial_);
    } else {
        RCLCPP_WARN(this->get_logger(), "No camera IP or serial specified, will not auto-connect");
    }
    
    if (connected) {
        RCLCPP_INFO(this->get_logger(), "Successfully connected to camera");
        camera_connected_ = true;
        
        // 设置相机参数
        setCameraParametersFromROS();
        
        // 开始采集
        if (camera_controller_->startStreaming()) {
            RCLCPP_INFO(this->get_logger(), "Started image streaming");
        } else {
            RCLCPP_ERROR(this->get_logger(), "Failed to start image streaming");
        }
    } else {
        RCLCPP_ERROR(this->get_logger(), "Failed to connect to camera");
    }
}

void HikCameraNode::setupDiagnostics()
{
    diagnostic_updater_.setHardwareID(camera_name_);
    diagnostic_updater_.add("Camera Status", this, &HikCameraNode::cameraDiagnostics);
}

void HikCameraNode::setupServices()
{
    connect_service_ = this->create_service<std_srvs::srv::Trigger>(
        "connect_camera",
        std::bind(&HikCameraNode::handleConnectService, this,
                 std::placeholders::_1, std::placeholders::_2));
                 
    disconnect_service_ = this->create_service<std_srvs::srv::Trigger>(
        "disconnect_camera",
        std::bind(&HikCameraNode::handleDisconnectService, this,
                 std::placeholders::_1, std::placeholders::_2));
}

void HikCameraNode::imageCallback(const sensor_msgs::msg::Image& image)
{
    frame_count_++;
    last_frame_time_ = this->now();
    
    // 发布图像和相机信息
    auto camera_info = camera_info_manager_->getCameraInfo();
    camera_info.header = image.header;
    camera_pub_.publish(image, camera_info);
    
    // 更新诊断
    diagnostic_updater_.update();
}

void HikCameraNode::errorCallback(const std::string& error_msg)
{
    RCLCPP_ERROR(this->get_logger(), "%s", error_msg.c_str());
    
    // 如果发生错误，标记相机为断开连接
    camera_connected_ = false;
}

void HikCameraNode::reconnectTimerCallback()
{
    if (!camera_connected_ && camera_controller_) {
        RCLCPP_INFO(this->get_logger(), "Attempting to reconnect to camera...");
        
        bool connected = false;
        if (!camera_ip_.empty()) {
            connected = camera_controller_->connectByIP(camera_ip_);
        } else if (!camera_serial_.empty()) {
            connected = camera_controller_->connectBySerial(camera_serial_);
        }
        
        if (connected) {
            RCLCPP_INFO(this->get_logger(), "Reconnected to camera successfully");
            camera_connected_ = true;
            setCameraParametersFromROS();
            camera_controller_->startStreaming();
        }
    }
}

void HikCameraNode::paramUpdateTimerCallback()
{
    if (camera_connected_) {
        setCameraParametersFromROS();
    }
}

void HikCameraNode::handleConnectService(
    const std_srvs::srv::Trigger::Request::SharedPtr request,
    std_srvs::srv::Trigger::Response::SharedPtr response)
{
    (void)request; // 未使用参数
    
    if (camera_connected_) {
        response->success = true;
        response->message = "Camera is already connected";
        return;
    }
    
    bool connected = false;
    if (!camera_ip_.empty()) {
        connected = camera_controller_->connectByIP(camera_ip_);
    } else if (!camera_serial_.empty()) {
        connected = camera_controller_->connectBySerial(camera_serial_);
    }
    
    if (connected) {
        camera_connected_ = true;
        setCameraParametersFromROS();
        camera_controller_->startStreaming();
        response->success = true;
        response->message = "Camera connected successfully";
    } else {
        response->success = false;
        response->message = "Failed to connect to camera";
    }
}

void HikCameraNode::handleDisconnectService(
    const std_srvs::srv::Trigger::Request::SharedPtr request,
    std_srvs::srv::Trigger::Response::SharedPtr response)
{
    (void)request; // 未使用参数
    
    if (!camera_connected_) {
        response->success = true;
        response->message = "Camera is already disconnected";
        return;
    }
    
    if (camera_controller_->disconnect()) {
        camera_connected_ = false;
        response->success = true;
        response->message = "Camera disconnected successfully";
    } else {
        response->success = false;
        response->message = "Failed to disconnect camera";
    }
}

void HikCameraNode::cameraDiagnostics(diagnostic_updater::DiagnosticStatusWrapper& status)
{
    status.add("Camera Connected", camera_connected_);
    status.add("Frame Count", frame_count_);
    
    if (camera_connected_) {
        status.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "Camera operating normally");
        
        // 添加相机参数信息
        if (camera_controller_) {
            status.add("Exposure Time", camera_controller_->getExposureTime());
            status.add("Gain", camera_controller_->getGain());
            status.add("Frame Rate", camera_controller_->getFrameRate());
            status.add("Pixel Format", camera_controller_->getPixelFormat());
        }
    } else {
        status.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "Camera disconnected");
    }
}

void HikCameraNode::setCameraParametersFromROS()
{
    if (!camera_controller_ || !camera_connected_) {
        return;
    }
    
    // 获取当前ROS参数
    auto exposure_time = this->get_parameter("exposure_time").as_double();
    auto gain = this->get_parameter("gain").as_double();
    auto frame_rate = this->get_parameter("frame_rate").as_double();
    auto pixel_format = this->get_parameter("pixel_format").as_string();
    
    // 设置相机参数
    camera_controller_->setExposureTime(exposure_time);
    camera_controller_->setGain(gain);
    camera_controller_->setFrameRate(frame_rate);
    camera_controller_->setPixelFormat(pixel_format);
}

void HikCameraNode::getCameraParametersToROS()
{
    if (!camera_controller_ || !camera_connected_) {
        return;
    }
    
    // 从相机获取当前参数值并更新ROS参数
    double exposure_time = camera_controller_->getExposureTime();
    double gain = camera_controller_->getGain();
    double frame_rate = camera_controller_->getFrameRate();
    std::string pixel_format = camera_controller_->getPixelFormat();
    
    this->set_parameter(rclcpp::Parameter("exposure_time", exposure_time));
    this->set_parameter(rclcpp::Parameter("gain", gain));
    this->set_parameter(rclcpp::Parameter("frame_rate", frame_rate));
    this->set_parameter(rclcpp::Parameter("pixel_format", pixel_format));
}

} // namespace hik_camera

RCLCPP_COMPONENTS_REGISTER_NODE(hik_camera::HikCameraNode)
