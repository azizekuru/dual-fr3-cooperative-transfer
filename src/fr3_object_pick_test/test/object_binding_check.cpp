// ROS data isolation only: no Gazebo and no arm/controller commands.
#include <thread>
#include "fr3_cooperative_control/box_tracker.hpp"
#include "fr3_cooperative_control/contact_monitor.hpp"
namespace fc=fr3_cooperative_control;
using namespace std::chrono_literals;

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);int rc=0;
  try {
    const auto legacy=fc::makeObjectBinding();
    fc::require(legacy.id=="target_box" && legacy.pose_topic=="/target_box/pose" && legacy.contact_topic=="/placement/box_contacts","Legacy object defaults changed");
    const auto a=fc::makeObjectBinding("binding_a"),b=fc::makeObjectBinding("binding_a2");
    fc::require(a.matches("binding_a::link::col") && !a.matches("binding_a2::link::col") && !a.matches("other::binding_a::col"),"Object model matching is not exact");
    for(const std::string id:std::vector<std::string>{"", "1bad", "a::b", "../bad", "with space", "fr3_duo_gazebo", std::string(65,'a')}) {
      bool rejected=false;try{fc::makeObjectBinding(id);}catch(const std::invalid_argument &){rejected=true;}
      fc::require(rejected,"Invalid object identity accepted");
    }
    auto options=[](const std::string & id) {rclcpp::NodeOptions o;o.automatically_declare_parameters_from_overrides(true);o.parameter_overrides({rclcpp::Parameter("object_id",id)});return o;};
    auto na=std::make_shared<rclcpp::Node>("binding_check_a",options(a.id));
    auto nb=std::make_shared<rclcpp::Node>("binding_check_b",options(b.id));
    auto harness=std::make_shared<rclcpp::Node>("binding_check_source");
    fc::BoxTracker pa(na,.04,.05),pb(nb,.04,.05);
    fc::ContactPolicy policy;policy.support_collision="board_fixture";policy.seat_allows_support_only=true;
    fc::ArmNames left("left"),right("right");
    fc::ContactMonitor ca(na,left,policy),cb(nb,right,policy);
    ca.addSurface("FIXTURE","/binding_check/surface","board_fixture",true);
    cb.addSurface("FIXTURE","/binding_check/surface","board_fixture",true);
    auto pose_a=harness->create_publisher<geometry_msgs::msg::PoseStamped>(a.pose_topic,rclcpp::SensorDataQoS());
    auto pose_b=harness->create_publisher<geometry_msgs::msg::PoseStamped>(b.pose_topic,rclcpp::SensorDataQoS());
    auto contact_a=harness->create_publisher<ros_gz_interfaces::msg::Contacts>(a.contact_topic,rclcpp::SensorDataQoS());
    auto contact_b=harness->create_publisher<ros_gz_interfaces::msg::Contacts>(b.contact_topic,rclcpp::SensorDataQoS());
    auto surface=harness->create_publisher<ros_gz_interfaces::msg::Contacts>("/binding_check/surface",rclcpp::SensorDataQoS());
    size_t observed=0;
    auto witness=harness->create_subscription<ros_gz_interfaces::msg::Contacts>(a.contact_topic,rclcpp::SensorDataQoS(),[&](const ros_gz_interfaces::msg::Contacts &){++observed;});
    rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(na);executor.add_node(nb);executor.add_node(harness);
    const auto fingers=[](const std::string & id,const fc::ArmNames & names) {
      ros_gz_interfaces::msg::Contacts msg;
      for(const auto & finger:{names.left_finger,names.right_finger}) {
        ros_gz_interfaces::msg::Contact c;c.collision1.name=id+"::link::col";c.collision2.name="fr3_duo_gazebo::"+finger+"::col";msg.contacts.push_back(c);
      }
      return msg;
    };
    const auto pump=[&](const auto & publish,const auto & ready) {
      const auto deadline=fc::Wall::now()+6s;
      do {publish();executor.spin_some();std::this_thread::sleep_for(20ms);} while(!ready() && fc::Wall::now()<deadline);
      executor.spin_some();fc::require(ready(),"Object binding stream timeout");
    };
    // A message about B is deliberately injected into A's topic.
    pump([&]{contact_a->publish(fingers(b.id,left));},[&]{return observed>=4;});
    fc::require(!ca.anyBoxContactSeen() && !ca.fingersFresh(1s),"Wrong object contaminated finger monitor");
    // Parameters changed after construction must not redirect an active binding.
    na->set_parameter(rclcpp::Parameter("object_id","changed_after_start"));
    pump([&]{
      geometry_msgs::msg::PoseStamped x;x.header.stamp=harness->now();x.pose.orientation.w=1;
      x.pose.position.x=.1;x.pose.position.y=.2;x.pose.position.z=.3;pose_a->publish(x);
      x.pose.position.x=1.1;x.pose.position.y=1.2;x.pose.position.z=1.3;pose_b->publish(x);
      contact_a->publish(fingers(a.id,left));contact_b->publish(fingers(b.id,right));
    },[&]{return pa.received() && pb.received() && ca.fingersFresh(1s) && cb.fingersFresh(1s);});
    const auto ap=pa.fresh(),bp=pb.fresh();
    fc::require(std::abs(ap.position.x-.1)<1e-9 && std::abs(ap.position.z-.25)<1e-9 && std::abs(bp.position.x-1.1)<1e-9 && std::abs(bp.position.z-1.25)<1e-9,"Object pose streams crossed or offset changed");
    ros_gz_interfaces::msg::Contacts supported;ros_gz_interfaces::msg::Contact c;
    c.collision1.name=b.id+"::link::col";c.collision2.name="fixture::board_fixture";
    geometry_msgs::msg::Vector3 normal;normal.z=1;c.normals={normal};c.depths={.000002};supported.contacts={c};
    pump([&]{surface->publish(supported);contact_b->publish(supported);},[&]{return cb.support().seen && cb.surfaceBox("FIXTURE").seen;});
    fc::require(!ca.support().seen && !ca.surfaceBox("FIXTURE").seen,"B support was incorrectly attributed to A");
    RCLCPP_INFO(harness->get_logger(),"OBJECT BINDING CHECK PASSED: separate pose/finger/support streams, prefix rejection and frozen instance bindings; no robot motion");
  }catch(const std::exception & e){fprintf(stderr,"OBJECT BINDING CHECK FAILED: %s\n",e.what());rc=1;}
  rclcpp::shutdown();return rc;
}
