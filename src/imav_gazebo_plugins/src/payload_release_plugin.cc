// Atuador de soltura do cone da Missao 3.
//
// O contrato ROS e o mesmo que um backend de servo real deve implementar:
// `/payload/release` aceita std_srvs/Trigger e `/payload/status` informa
// ARMED ou RELEASED. No simulador, a solicitacao e aplicada na thread de
// fisica e desprende a junta fixa; depois disso o cone cai por gravidade.

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace gazebo
{
class PayloadReleasePlugin : public ModelPlugin
{
public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    this->model = model;
    const std::string jointName = sdf->HasElement("joint_name") ?
      sdf->Get<std::string>("joint_name") : "payload_joint";
    this->joint = model->GetJoint(jointName);
    if (!this->joint)
    {
      gzerr << "[payload_release] junta nao encontrada: " << jointName << "\n";
      return;
    }

    this->node = gazebo_ros::Node::Get(sdf);
    this->status = this->node->create_publisher<std_msgs::msg::String>(
      "/payload/status", rclcpp::QoS(1).transient_local());
    this->service = this->node->create_service<std_srvs::srv::Trigger>(
      "/payload/release",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> response)
      {
        if (this->released.load())
        {
          response->success = false;
          response->message = "payload ja liberado";
          return;
        }
        this->requested.store(true);
        response->success = true;
        response->message = "soltura enfileirada na thread de fisica";
      });
    this->timer = this->node->create_wall_timer(
      std::chrono::milliseconds(250), [this]() {this->PublishStatus();});
    this->connection = event::Events::ConnectWorldUpdateBegin(
      std::bind(&PayloadReleasePlugin::OnUpdate, this));
    this->PublishStatus();
  }

private:
  void PublishStatus()
  {
    if (!this->status)
      return;
    std_msgs::msg::String message;
    message.data = this->released.load() ?
      "{\"state\":\"RELEASED\"}" : "{\"state\":\"ARMED\"}";
    this->status->publish(message);
  }

  void OnUpdate()
  {
    if (!this->requested.exchange(false) || this->released.load())
      return;
    this->joint->Detach();
    this->released.store(true);
    this->PublishStatus();
    gzmsg << "[payload_release] cone liberado; junta desprendida\n";
  }

  physics::ModelPtr model;
  physics::JointPtr joint;
  gazebo_ros::Node::SharedPtr node;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr service;
  rclcpp::TimerBase::SharedPtr timer;
  event::ConnectionPtr connection;
  std::atomic<bool> requested{false};
  std::atomic<bool> released{false};
};

GZ_REGISTER_MODEL_PLUGIN(PayloadReleasePlugin)
}  // namespace gazebo
