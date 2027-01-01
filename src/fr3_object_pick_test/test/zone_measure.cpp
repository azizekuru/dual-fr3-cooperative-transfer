// Offline zone measurement for a possible table zone lock.
//
// Replays a recorded joint CSV (header: t,<joint names...>) on the MoveIt
// robot model and reports, per sample, the distance between the two arms and
// each arm's distance to the shared table zone (a box over the table). The
// summary answers: while both arms are outside the table zone, how close do
// they ever get to each other? Held objects are not modelled (joint data only).
//
// Parameters: csv (path), zone_center [x,y,z], zone_size [x,y,z], out (optional
// per-sample CSV), plus robot_description / robot_description_semantic.
#include <rclcpp/rclcpp.hpp>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/planning_scene/planning_scene.h>
#include <geometric_shapes/shapes.h>
#include <fstream>
#include <sstream>
#include <limits>

namespace {
std::vector<std::string> split(const std::string & line) {
  std::vector<std::string> out;std::stringstream ss(line);std::string item;
  while(std::getline(ss,item,',')) out.push_back(item);
  return out;
}

struct Stat {
  double min=std::numeric_limits<double>::infinity(),t=0.;int n=0;
  void add(double d,double time) {++n;if(d<min) {min=d;t=time;}}
};
}  // namespace

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  auto node=std::make_shared<rclcpp::Node>("prism_zone_measure",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  int code=0;
  try {
    robot_model_loader::RobotModelLoader loader(node);auto model=loader.getModel();
    if(!model) throw std::runtime_error("Robot model missing");
    const auto center=node->get_parameter("zone_center").as_double_array();
    const auto size=node->get_parameter("zone_size").as_double_array();
    const auto path=node->get_parameter("csv").as_string();
    const std::string out_path=node->has_parameter("out") ? node->get_parameter("out").as_string() : "";

    auto scene=std::make_shared<planning_scene::PlanningScene>(model);
    {
      moveit_msgs::msg::CollisionObject zone;zone.id="table_zone";zone.header.frame_id=model->getModelFrame();
      shape_msgs::msg::SolidPrimitive box;box.type=box.BOX;box.dimensions={size[0],size[1],size[2]};
      geometry_msgs::msg::Pose p;p.position.x=center[0];p.position.y=center[1];p.position.z=center[2];p.orientation.w=1;
      zone.primitives.push_back(box);zone.primitive_poses.push_back(p);zone.operation=zone.ADD;
      if(!scene->processCollisionObjectMsg(zone)) throw std::runtime_error("Cannot add zone box");
    }
    // Centre plane y=0 (thin slab) in its own scene: a time-independent bound.
    // If each arm stays d_l and d_r away from it while outside the table zone,
    // the arms are at least d_l+d_r apart in any timing of their motions.
    auto mid=std::make_shared<planning_scene::PlanningScene>(model);
    {
      moveit_msgs::msg::CollisionObject slab;slab.id="centre_plane";slab.header.frame_id=model->getModelFrame();
      shape_msgs::msg::SolidPrimitive box;box.type=box.BOX;box.dimensions={6.,.001,6.};
      geometry_msgs::msg::Pose p;p.orientation.w=1;
      slab.primitives.push_back(box);slab.primitive_poses.push_back(p);slab.operation=slab.ADD;
      if(!mid->processCollisionObjectMsg(slab)) throw std::runtime_error("Cannot add centre plane");
    }
    // Arm-vs-arm only: every pair allowed except a left arm link against a right arm link.
    collision_detection::AllowedCollisionMatrix arms;
    std::vector<std::string> left,right;
    for(const auto * link:model->getJointModelGroup("arm_1")->getUpdatedLinkModelsSet()) left.push_back(link->getName());
    for(const auto * link:model->getJointModelGroup("arm_2")->getUpdatedLinkModelsSet()) right.push_back(link->getName());
    for(const auto & name:model->getLinkModelNamesWithCollisionGeometry()) arms.setDefaultEntry(name,true);
    for(const auto & a:left) for(const auto & b:right) arms.setEntry(a,b,false);

    const auto zoneDistance=[&](const moveit::core::RobotState & s,const char * group,bool plane=false) {
      collision_detection::DistanceRequest req;collision_detection::DistanceResult res;
      req.group_name=group;req.enableGroup(model);req.enable_signed_distance=true;
      (plane ? mid : scene)->getCollisionEnv()->distanceRobot(req,res,s);
      return res.minimum_distance.distance;
    };
    const auto armDistance=[&](const moveit::core::RobotState & s,std::string & pair) {
      collision_detection::DistanceRequest req;collision_detection::DistanceResult res;
      req.acm=&arms;req.enable_signed_distance=true;
      scene->getCollisionEnv()->distanceSelf(req,res,s);
      pair=res.minimum_distance.link_names[0]+" <-> "+res.minimum_distance.link_names[1];
      return res.minimum_distance.distance;
    };

    std::ifstream in(path);if(!in) throw std::runtime_error("Cannot open "+path);
    std::string line;std::getline(in,line);
    const auto header=split(line);
    std::vector<std::string> names(header.begin()+1,header.end());
    for(const auto & n:names) if(!model->hasJointModel(n)) throw std::runtime_error("Unknown joint "+n);
    std::ofstream out;if(!out_path.empty()) out.open(out_path),out<<"t,left_zone,right_zone,left_plane,right_plane,arm_distance,pair,lx,ly,lz,rx,ry,rz\n";

    moveit::core::RobotState state(model);state.setToDefaultValues();
    Stat free_,one_in,both_in,any;Stat left_zone,right_zone,left_plane,right_plane;
    std::string left_plane_link,right_plane_link;
    std::string free_pair,any_pair;
    double in_left=0,in_right=0,in_both=0,last_t=-1;int rows=0;
    while(std::getline(in,line)) {
      const auto cells=split(line);if(cells.size()!=header.size()) continue;
      const double t=std::stod(cells[0]);
      for(size_t i=0;i<names.size();++i) state.setVariablePosition(names[i],std::stod(cells[i+1]));
      state.update();
      const double lz=zoneDistance(state,"arm_1"),rz=zoneDistance(state,"arm_2");
      const double lp=zoneDistance(state,"arm_1",true),rp=zoneDistance(state,"arm_2",true);
      std::string pair;const double d=armDistance(state,pair);
      const bool li=lz<=0.,ri=rz<=0.;
      const double dt=last_t<0 ? 0. : t-last_t;last_t=t;
      in_left+=li*dt;in_right+=ri*dt;in_both+=(li&&ri)*dt;
      if(d<any.min) any_pair=pair;
      any.add(d,t);
      if(!li && !ri) {if(d<free_.min) free_pair=pair;free_.add(d,t);}
      else if(li && ri) both_in.add(d,t);
      else one_in.add(d,t);
      left_zone.add(lz,t);right_zone.add(rz,t);
      if(!li) left_plane.add(lp,t);
      if(!ri) right_plane.add(rp,t);
      if(out) out<<t<<','<<lz<<','<<rz<<','<<lp<<','<<rp<<','<<d<<','<<pair;
      for(const char * tcp:{"left_fr3v2_hand_tcp","right_fr3v2_hand_tcp"}) {
        const auto & p=state.getGlobalLinkTransform(tcp).translation();
        out<<','<<p.x()<<','<<p.y()<<','<<p.z();
      }
      out<<'\n';
      ++rows;
    }
    if(!rows) throw std::runtime_error("No samples in "+path);
    const auto show=[](const char * label,const Stat & s) {
      if(!s.n) std::printf("  %-34s no samples\n",label);
      else std::printf("  %-34s min %.3f m at t=%.1f s (%d samples)\n",label,s.min,s.t,s.n);
    };
    std::printf("ZONE MEASURE: %d samples, %.1f s\n",rows,last_t);
    std::printf("  time in table zone: left %.1f s, right %.1f s, both at once %.1f s\n",in_left,in_right,in_both);
    show("arm distance, both outside zone:",free_);
    if(free_.n) std::printf("    closest pair: %s\n",free_pair.c_str());
    show("arm distance, one arm in zone:",one_in);
    show("arm distance, both in zone:",both_in);
    show("arm distance, overall:",any);
    std::printf("    closest pair: %s\n",any_pair.c_str());
    show("left to centre plane, outside zone:",left_plane);
    show("right to centre plane, outside zone:",right_plane);
    if(left_plane.n && right_plane.n)
      std::printf("  timing-independent bound outside zone: %.3f m%s\n",left_plane.min+right_plane.min,
                  left_plane.min<=0 || right_plane.min<=0 ? " (an arm crosses the centre plane: bound not valid)" : "");
  } catch(const std::exception & e) {
    RCLCPP_ERROR(node->get_logger(),"%s",e.what());code=1;
  }
  rclcpp::shutdown();
  return code;
}
