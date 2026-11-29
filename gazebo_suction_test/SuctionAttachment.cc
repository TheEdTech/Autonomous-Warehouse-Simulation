// Simplified vacuum attachment for one known 0.4 m test box.
// Uses a pose gate and a fixed physics constraint, not vacuum / seal physics.
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <sstream>
#include <string>
#include <gz/common/Console.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/transport/Node.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>

namespace warehouse_test
{
class SuctionAttachment final : public gz::sim::System,
  public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate
{
  public: void Configure(const gz::sim::Entity &_entity,
      const std::shared_ptr<const sdf::Element> &,
      gz::sim::EntityComponentManager &, gz::sim::EventManager &) override
  {
    this->model = _entity;
    this->node.Subscribe("/suction/enable", &SuctionAttachment::OnEnable, this);
    this->status = this->node.Advertise<gz::msgs::Boolean>("/suction/attached");
    this->debug = this->node.Advertise<gz::msgs::StringMsg>("/suction/debug");
    gzmsg << "Suction ready: /suction/enable (Boolean), starts OFF. "
          << "Attachment requires the cup near the box top and facing down.\n";
    this->Publish(false);
  }

  public: void PreUpdate(const gz::sim::UpdateInfo &_info,
      gz::sim::EntityComponentManager &_ecm) override
  {
    if (_info.paused) return;
    const bool enabled = this->requested.load();
    std::string diagnostic = enabled ? "waiting_for_links" : "suction_disabled";
    if (this->joint != gz::sim::kNullEntity) diagnostic = "attachment_requested";
    if (!enabled && this->joint != gz::sim::kNullEntity)
    {
      _ecm.RequestRemoveEntity(this->joint);
      this->joint = gz::sim::kNullEntity;
      gzmsg << "Suction OFF: box released.\n";
      this->Publish(false);
      // Wait for the physics removal before accepting another attach request.
      return;
    }
    if (enabled && this->joint == gz::sim::kNullEntity)
    {
      const auto parent = gz::sim::Model(this->model).LinkByName(_ecm, "suction_tool_link");
      const auto box = _ecm.EntityByComponents(
        gz::sim::components::Name("test_box"), gz::sim::components::Model());
      const auto child = box == gz::sim::kNullEntity ? gz::sim::kNullEntity :
        gz::sim::Model(box).LinkByName(_ecm, "body");
      if (parent != gz::sim::kNullEntity && child != gz::sim::kNullEntity)
      {
        // Explicitly request physics-updated link poses, including non-canonical
        // arm links. Do not rely only on the initial relative link poses.
        if (!_ecm.Component<gz::sim::components::WorldPose>(parent))
        {
          _ecm.CreateComponent(parent, gz::sim::components::WorldPose(
            gz::sim::worldPose(parent, _ecm)));
          return;
        }
        if (!_ecm.Component<gz::sim::components::WorldPose>(child))
        {
          _ecm.CreateComponent(child, gz::sim::components::WorldPose(
            gz::sim::worldPose(child, _ecm)));
          return;
        }
        const auto cupPose = _ecm.Component<gz::sim::components::WorldPose>(parent)->Data();
        const auto boxPose = _ecm.Component<gz::sim::components::WorldPose>(child)->Data();
        // Derived from the actual exported cup: its sealing face is +97.5 mm
        // along the suction link's local Z axis after the mesh origin rotation.
        const auto tip = cupPose.Pos() + cupPose.Rot().RotateVector({0, 0, 0.0975});
        const auto pointInBox = boxPose.Rot().RotateVectorReverse(tip - boxPose.Pos());
        const auto cupAxis = cupPose.Rot().RotateVector(gz::math::Vector3d::UnitZ);
        const auto topNormal = boxPose.Rot().RotateVector(gz::math::Vector3d::UnitZ);
        const double gap = pointInBox.Z() - 0.20;
        // Keep the complete 160 mm cup within the 400 mm box top. Allow a
        // 12 mm approach tolerance to avoid requiring collision penetration.
        const bool close = std::abs(pointInBox.X()) <= 0.11 &&
          std::abs(pointInBox.Y()) <= 0.11 && gap >= -0.005 && gap <= 0.012;
        const bool aligned = cupAxis.Dot(topNormal) <= -0.95;
        std::ostringstream detail;
        detail << "waiting_for_pose dx=" << pointInBox.X()
          << " dy=" << pointInBox.Y() << " gap=" << gap
          << " normal_dot=" << cupAxis.Dot(topNormal);
        diagnostic = detail.str();
        if (close && aligned)
        {
          this->joint = _ecm.CreateEntity();
          _ecm.CreateComponent(this->joint, gz::sim::components::DetachableJoint(
            gz::sim::components::DetachableJointInfo{parent, child, "fixed"}));
          gzmsg << "Suction ON: fixed attachment created at the current pose.\n";
          this->Publish(true);
          diagnostic = "attachment_requested";
        }
      }
    }
    if (_info.simTime < this->lastStatus ||
        _info.simTime - this->lastStatus >= std::chrono::milliseconds(250))
    {
      this->Publish(this->joint != gz::sim::kNullEntity);
      gz::msgs::StringMsg detail;
      detail.set_data(diagnostic);
      this->debug.Publish(detail);
      this->lastStatus = _info.simTime;
    }
  }

  private: void OnEnable(const gz::msgs::Boolean &_message)
  {
    this->requested.store(_message.data());
  }

  private: void Publish(bool _attached)
  {
    gz::msgs::Boolean message;
    message.set_data(_attached);
    this->status.Publish(message);
  }

  private: gz::sim::Entity model{gz::sim::kNullEntity};
  private: gz::sim::Entity joint{gz::sim::kNullEntity};
  private: std::atomic<bool> requested{false};
  private: std::chrono::steady_clock::duration lastStatus{};
  private: gz::transport::Node node;
  private: gz::transport::Node::Publisher status;
  private: gz::transport::Node::Publisher debug;
};
}

GZ_ADD_PLUGIN(warehouse_test::SuctionAttachment, gz::sim::System,
  warehouse_test::SuctionAttachment::ISystemConfigure,
  warehouse_test::SuctionAttachment::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(warehouse_test::SuctionAttachment, "warehouse_test::SuctionAttachment")
