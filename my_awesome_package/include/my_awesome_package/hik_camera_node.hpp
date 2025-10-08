#ifndef HIK_CAMERA_HIK_CAMERA_NODE_HPP
#define HIK_CAMERA_HIK_CAMERA_NODE_HPP

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <image_transport/image_transport.hpp>
#include <camera_info_manager/camera_info_manager.hpp>

#include "hik_camera/mvs_controller.hpp"

namespace hik_camera
{

class HikCameraNode : public rclcpp::Node
{
public:
    explicit HikCameraNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
    ~HikCameraNode();

private:
    // MVS控制器
    std::unique_ptr<MVSCameraController> camera_controller_;
    
    // ROS2组件
    std::shared_ptr<image_transport::ImageTransport> image_transport_;
    image_transport::CameraPublisher camera_pub_;
    std::shared_ptr<camera_info_manager::CameraInfoManager> camera_info_manager_;
    
    // 诊断更新器
    diagnostic_updater::Updater diagnostic_updater_;
    
    // 服务
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr connect_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr disconnect_service_;
    
    // 定时器
    rclcpp::TimerBase::SharedPtr reconnect_timer_;
    rclcpp::TimerBase::SharedPtr param_update_timer_;
    
    // 参数
    std::string camera_ip_;
    std::string camera_serial_;
    std::string camera_name_;
    std::string camera_info_url_;
    bool auto_reconnect_;
    double reconnect_interval_;
    
    // 状态变量
    std::atomic<bool> camera_connected_;
    std::atomic<int> frame_count_;
    rclcpp::Time last_frame_time_;
    
    // 初始化方法
    void declareParameters();
    void initializeCameraController();
    void setupDiagnostics();
    void setupServices();
    
    // 回调方法
    void imageCallback(const sensor_msgs::msg::Image& image);
    void errorCallback(const std::string& error_msg);
    void reconnectTimerCallback();
    void paramUpdateTimerCallback();
    
    // 服务处理
    void handleConnectService(
        const std_srvs::srv::Trigger::Request::SharedPtr request,
        std_srvs::srv::Trigger::Response::SharedPtr response);
        
    void handleDisconnectService(
        const std_srvs::srv::Trigger::Request::SharedPtr request,
        std_srvs::srv::Trigger::Response::SharedPtr response);
    
    // 诊断方法
    void cameraDiagnostics(diagnostic_updater::DiagnosticStatusWrapper& status);
    
    // 参数管理
    void updateCameraParameters();
    void setCameraParametersFromROS();
    void getCameraParametersToROS();
};

} // namespace hik_camera

#endif // HIK_CAMERA_HIK_CAMERA_NODE_HPP
