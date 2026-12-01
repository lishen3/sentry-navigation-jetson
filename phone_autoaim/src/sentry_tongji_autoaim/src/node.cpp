// ROS adapter for the pinned MIT Tongji core. No device command publishers.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <string>
#include <nlohmann/json.hpp>
#include <yaml-cpp/yaml.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/string.hpp>
#include <cv_bridge/cv_bridge.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/time.h>
#include <auto_aim_interfaces/msg/armors.hpp>
#include <auto_aim_interfaces/msg/target.hpp>
#include "tasks/auto_aim/yolos/yolo11.hpp"
#include "tasks/auto_aim/detector.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tools/math_tools.hpp"

using json = nlohmann::json;
using Steady = std::chrono::steady_clock;

class TongjiNode : public rclcpp::Node {
 public:
  TongjiNode() : Node("tongji_autoaim") {
    config_path_ = declare_parameter<std::string>("config_path", "");
    mode_ = declare_parameter<std::string>("orientation_mode", "fixed_camera");
    profile_ = declare_parameter<std::string>("profile", "standard");
    color_ = declare_parameter<std::string>("color", "both");
    detector_type_ = declare_parameter<std::string>("detector", "traditional");
    expected_type_ = declare_parameter<std::string>("expected_armor_type", "small");
    bullet_speed_ = declare_parameter<double>("bullet_speed", 20.0);
    simulation_ = get_parameter("use_sim_time").as_bool();
    target_frame_ = declare_parameter<std::string>("target_frame", "odom");
    gimbal_frame_ = declare_parameter<std::string>("gimbal_frame", "gimbal_pitch");
    muzzle_frame_ = declare_parameter<std::string>("muzzle_frame", "speed_monitor");
    if (mode_ != "fixed_camera" && mode_ != "imu" && mode_ != "tf") throw std::runtime_error("Unknown orientation mode");
    if (simulation_ != (mode_ == "tf")) throw std::runtime_error("Simulation requires tf mode; real-camera entry uses fixed_camera or measured imu mode");
    if (simulation_ && profile_ == "phone") throw std::runtime_error("Phone profile is not a simulation model");
    if (mode_ == "tf") {
      tf_buffer_=std::make_unique<tf2_ros::Buffer>(get_clock());
      tf_listener_=std::make_unique<tf2_ros::TransformListener>(*tf_buffer_,this,true);
    }
    if (!std::isfinite(bullet_speed_) || bullet_speed_ < 14) throw std::runtime_error("Bullet speed must be configured >=14 m/s");
    cfg_ = YAML::LoadFile(config_path_);
    if (mode_ == "imu" && (!cfg_["extrinsics_calibrated"] || !cfg_["extrinsics_calibrated"].as<bool>()))
      throw std::runtime_error("IMU mode requires measured camera/gimbal extrinsics");
    expected_k_ = cfg_["camera_matrix"].as<std::vector<double>>();
    expected_d_ = cfg_["distort_coeffs"].as<std::vector<double>>();
    width_ = cfg_["image_width"].as<int>(); height_ = cfg_["image_height"].as<int>();
    auto r = cfg_["R_camera2gimbal"].as<std::vector<double>>();
    auto t = cfg_["t_camera2gimbal"].as<std::vector<double>>();
    if (expected_k_.size()!=9 || expected_d_.size()!=5 || r.size()!=9 || t.size()!=3)
      throw std::runtime_error("Invalid calibration arrays");
    r_cg_ = Eigen::Matrix<double,3,3,Eigen::RowMajor>(r.data()); t_cg_ = Eigen::Vector3d(t.data());
    cv_k_ = cv::Mat(3,3,CV_64F,expected_k_.data()).clone();
    cv_d_ = cv::Mat(1,5,CV_64F,expected_d_.data()).clone();
    solver_ = std::make_unique<auto_aim::Solver>(config_path_);
    tracker_ = std::make_unique<auto_aim::Tracker>(config_path_,*solver_);
    aimer_ = std::make_unique<auto_aim::Aimer>(config_path_);
    aimer_->debug_aim_point.valid = false;
    shooter_ = std::make_unique<auto_aim::Shooter>(config_path_);
    if (detector_type_=="yolo11") yolo_=std::make_unique<auto_aim::YOLO11>(config_path_,false);
    else if (detector_type_=="traditional") traditional_=std::make_unique<auto_aim::Detector>(config_path_,false);
    else throw std::runtime_error("Detector must be yolo11 or traditional");
    auto qos=rclcpp::SensorDataQoS().keep_last(1);
    target_pub_=create_publisher<auto_aim_interfaces::msg::Target>("tongji/target",qos);
    armor_pub_=create_publisher<auto_aim_interfaces::msg::Armors>("detector/armors",qos);
    image_pub_=create_publisher<sensor_msgs::msg::Image>("vision/image",qos);
    jpeg_pub_=create_publisher<sensor_msgs::msg::CompressedImage>("vision/image/compressed",qos);
    status_pub_=create_publisher<std_msgs::msg::String>("tongji/status",10);
    view_status_pub_=create_publisher<std_msgs::msg::String>("vision/status",10);
    aim_pub_=create_publisher<std_msgs::msg::String>("tongji/aim",10);
    info_sub_=create_subscription<sensor_msgs::msg::CameraInfo>("front_industrial_camera/camera_info",qos,
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr c){
        calibrated_ = c->width==unsigned(width_) && c->height==unsigned(height_) &&
          c->distortion_model=="plumb_bob" && c->d.size()==5 && c->k[0]>0 && c->k[4]>0;
        if (calibrated_) {
          for(size_t i=0;i<9;i++) calibrated_ &= std::isfinite(c->k[i]) && std::abs(c->k[i]-expected_k_[i])<1e-6;
          for(size_t i=0;i<5;i++) calibrated_ &= std::isfinite(c->d[i]) && std::abs(c->d[i]-expected_d_[i])<1e-8;
        }
      });
    imu_sub_=create_subscription<sensor_msgs::msg::Imu>("tongji/gimbal_imu",rclcpp::SensorDataQoS().keep_last(200),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr m){
        Eigen::Quaterniond q(m->orientation.w,m->orientation.x,m->orientation.y,m->orientation.z);
        if(m->orientation_covariance[0]<0 || !q.coeffs().allFinite() || std::abs(q.norm()-1)>0.1) return;
        imu_.push_back({rclcpp::Time(m->header.stamp).seconds(),q.normalized()});
        while(imu_.size()>400) imu_.pop_front();
      });
    image_sub_=create_subscription<sensor_msgs::msg::Image>("front_industrial_camera/image",qos,
      [this](sensor_msgs::msg::Image::ConstSharedPtr m){on_image(m);});
    timer_=create_wall_timer(std::chrono::milliseconds(500),[this](){
      if(!last_status_.is_null() && Steady::now()-last_arrival_>std::chrono::seconds(1)) {
        auto stale=last_status_;stale["input_stale"]=true;stale["aim_control_candidate"]=false;
        stale["shoot_candidate"]=false;stale["tracker_state"]="input_stale";publish_status(stale);
        std_msgs::msg::String off;off.data=stale.dump();aim_pub_->publish(off);
        auto_aim_interfaces::msg::Target lost;lost.header.stamp=now();lost.header.frame_id=mode_=="tf" ? target_frame_ : (mode_=="fixed_camera" ? "tongji_fixed_camera_bench":"tongji_imu_reference");target_pub_->publish(lost);
      }
    });
    RCLCPP_INFO(get_logger(),"Tongji bd9f5e7: %s + Solver + Tracker + Aimer/Trajectory + feedback-gated Shooter; %s reference; diagnostic outputs only",
      detector_type_.c_str(),mode_.c_str());
  }
 private:
  void publish_status(const json &data) {
    std_msgs::msg::String msg;msg.data=data.dump();status_pub_->publish(msg);view_status_pub_->publish(msg);
  }
  void on_image(sensor_msgs::msg::Image::ConstSharedPtr msg) {
    if(!calibrated_ || int(msg->width)!=width_ || int(msg->height)!=height_) return;
    const double age=(now()-rclcpp::Time(msg->header.stamp)).seconds();
    if(!std::isfinite(age) || age<-.05 || age>.5) return;
    last_arrival_=Steady::now();
    const auto timestamp=simulation_ ? Steady::time_point(std::chrono::nanoseconds(rclcpp::Time(msg->header.stamp).nanoseconds())) :
      last_arrival_-std::chrono::duration_cast<Steady::duration>(std::chrono::duration<double>(age));
    const auto capture_ns=rclcpp::Time(msg->header.stamp).nanoseconds();
    if (last_capture_ns_>=0 && capture_ns<last_capture_ns_) {
      tracker_=std::make_unique<auto_aim::Tracker>(config_path_,*solver_);
      aimer_=std::make_unique<auto_aim::Aimer>(config_path_);
      shooter_=std::make_unique<auto_aim::Shooter>(config_path_);
      last_detection_ros_=-1e10;
    }
    last_capture_ns_=capture_ns;
    auto image=cv_bridge::toCvShare(msg,"bgr8")->image;
    try {
      auto armors=yolo_ ? yolo_->detect(image,int(processed_)) : traditional_->detect(image,int(processed_));
      armors.remove_if([this](const auto_aim::Armor &a){
        if(a.name==auto_aim::not_armor || (a.color!=auto_aim::red && a.color!=auto_aim::blue)) return true;
        if(color_=="red" && a.color!=auto_aim::red) return true;
        if(color_=="blue" && a.color!=auto_aim::blue) return true;
        return (expected_type_=="small" && a.type!=auto_aim::small) || (expected_type_=="large" && a.type!=auto_aim::big);
      });
      bool feedback=false;Eigen::Quaterniond q=Eigen::Quaterniond::Identity();double nearest=1e10;
      const double capture=rclcpp::Time(msg->header.stamp).seconds();
      for(const auto &s:imu_) if(std::abs(s.first-capture)<nearest) {nearest=std::abs(s.first-capture);q=s.second;}
      feedback=mode_=="imu" && nearest<=.05;
      bool reference_ready=mode_=="fixed_camera" || feedback;
      Eigen::Vector3d muzzle_origin=Eigen::Vector3d::Zero();
      Eigen::Vector3d feedback_ypr=Eigen::Vector3d::Zero();
      if(mode_=="tf") {
        reference_ready=false;feedback=false;
        try {
          const auto captured=tf_buffer_->lookupTransform(target_frame_,gimbal_frame_,
            tf2::TimePoint(std::chrono::nanoseconds(capture_ns)),tf2::durationFromSec(.1));
          const auto current=tf_buffer_->lookupTransform(target_frame_,gimbal_frame_,tf2::TimePointZero);
          const auto muzzle=tf_buffer_->lookupTransform(target_frame_,muzzle_frame_,tf2::TimePointZero);
          const double current_age=(now()-rclcpp::Time(current.header.stamp)).seconds();
          const double muzzle_age=(now()-rclcpp::Time(muzzle.header.stamp)).seconds();
          if(current_age<-.02 || current_age>.3 || muzzle_age<-.02 || muzzle_age>.3) throw std::runtime_error("Stale gimbal/muzzle TF");
          const auto &c=captured.transform;const auto &r=c.rotation;
          solver_->set_R_gimbal2world(Eigen::Quaterniond(r.w,r.x,r.y,r.z));
          solver_->set_gimbal_position({c.translation.x,c.translation.y,c.translation.z});
          const auto &mr=muzzle.transform.rotation;
          muzzle_origin=Eigen::Vector3d(muzzle.transform.translation.x,muzzle.transform.translation.y,muzzle.transform.translation.z)+
            Eigen::Quaterniond(mr.w,mr.x,mr.y,mr.z).toRotationMatrix()*Eigen::Vector3d(.15,0,0);
          const auto &cr=current.transform.rotation;
          feedback_ypr=tools::eulers(Eigen::Quaterniond(cr.w,cr.x,cr.y,cr.z).toRotationMatrix(),2,1,0);
          reference_ready=true;feedback=true;
        } catch(const std::exception &e) {
          RCLCPP_DEBUG_THROTTLE(get_logger(),*get_clock(),2000,"Waiting TF: %s",e.what());
        }
      }
      if(reference_ready && mode_!="tf") {
        solver_->set_R_gimbal2world(mode_=="fixed_camera" ? Eigen::Quaterniond::Identity() : q);
        feedback_ypr=tools::eulers(solver_->R_gimbal2world(),2,1,0);
      }
      if(!reference_ready) {
        tracker_=std::make_unique<auto_aim::Tracker>(config_path_,*solver_);
        armors.clear();
      }
      for(auto it=armors.begin();it!=armors.end();) {
        try {solver_->solve(*it);++it;} catch(const std::exception &) {it=armors.erase(it);}
      }
      const bool observed=!armors.empty();
      std::list<auto_aim::Target> targets;
      auto track_armors = armors;
      if (color_=="both") {
        if (tracker_->state()=="lost" && !armors.empty()) {
          auto best=std::max_element(armors.begin(),armors.end(),[](const auto &a,const auto &b){return a.confidence<b.confidence;});
          locked_color_=int(best->color);
        }
        track_armors.remove_if([this](const auto &a){return int(a.color)!=locked_color_;});
      }
      if(reference_ready) targets=tracker_->track(track_armors,timestamp,color_!="both");
      // An unrelated color/ID must not extend the tracked target's observation age.
      const bool matched_observation=!targets.empty() && std::any_of(
        track_armors.begin(),track_armors.end(),[&targets](const auto &a){
          return a.name==targets.front().name && a.type==targets.front().armor_type;
        });
      if(matched_observation) last_detection_ros_=capture;
      io::Command command{false,false,0,0};aimer_->debug_aim_point.valid=false;
      const double observation_age=now().seconds()-last_detection_ros_;
      bool fresh=observation_age>=-.05 && observation_age<.25;
      const auto state=tracker_->state();
      if(reference_ready && fresh && (state=="tracking" || state=="temp_lost"))
        command=aimer_->aim(targets,timestamp,bullet_speed_,true, std::max(0.,(now()-rclcpp::Time(msg->header.stamp)).seconds()),muzzle_origin);
      if(!std::isfinite(command.yaw) || !std::isfinite(command.pitch)) command={false,false,0,0};
      // Differentiate predictions from the SAME filtered state. Differences
      // between successive noisy PnP measurements are not angular velocity.
      double yaw_rate=0.,pitch_rate=0.;
      if(simulation_ && command.control) {
        auto future_aimer=*aimer_;
        auto future_command=future_aimer.aim(targets,timestamp,bullet_speed_,true,
          std::max(0.,(now()-rclcpp::Time(msg->header.stamp)).seconds())+.05,muzzle_origin);
        if(future_command.control) {
          yaw_rate=std::atan2(std::sin(future_command.yaw-command.yaw),std::cos(future_command.yaw-command.yaw))/.05;
          pitch_rate=(future_command.pitch-command.pitch)/.05;
        }
      }
      bool shoot=false;
      if(feedback && matched_observation && state=="tracking" && command.control &&
         (now()-rclcpp::Time(msg->header.stamp)).seconds()<.2)
        shoot=shooter_->shoot(command,*aimer_,targets,feedback_ypr,muzzle_origin);
      auto_aim_interfaces::msg::Target tracked;
      tracked.header=msg->header;
      tracked.header.frame_id=mode_=="tf" ? target_frame_ : (mode_=="fixed_camera" ? "tongji_fixed_camera_bench":"tongji_imu_reference");
      tracked.tracking=reference_ready && fresh && !targets.empty() &&
        (state=="tracking" || state=="temp_lost");
      if(tracked.tracking && !targets.empty()) {
        const auto &target=targets.front();const auto x=target.ekf_x();
        static const std::vector<std::string> names={"1","2","3","4","5","guard","outpost","base","negative"};
        tracked.id=names.at(target.name);tracked.armors_num=target.armor_xyza_list().size();
        tracked.position.x=x[0];tracked.position.y=x[2];tracked.position.z=x[4];
        tracked.velocity.x=x[1];tracked.velocity.y=x[3];tracked.velocity.z=x[5];
        tracked.yaw=x[6];tracked.v_yaw=x[7];tracked.radius_1=x[8];tracked.radius_2=x[8]+x[9];tracked.dz=x[10];
      }
      target_pub_->publish(tracked);
      auto_aim_interfaces::msg::Armors output;output.header=msg->header;
      json detections=json::array();
      const std::vector<std::string> labels={"1","2","3","4","5","guard","outpost","base","negative"};
      for(const auto &a:armors) {
        if(!a.xyz_in_camera.allFinite() || a.xyz_in_camera.z()<=0) continue;
        auto_aim_interfaces::msg::Armor armor;armor.number=labels.at(a.name);
        armor.type=a.type==auto_aim::small ? "small":"large";
        armor.distance_to_image_center=cv::norm(a.center-cv::Point2f(expected_k_[2],expected_k_[5]));
        armor.pose.position.x=a.xyz_in_camera.x();armor.pose.position.y=a.xyz_in_camera.y();armor.pose.position.z=a.xyz_in_camera.z();
        Eigen::Quaterniond rotation(a.R_armor2camera);rotation.normalize();
        armor.pose.orientation.x=rotation.x();armor.pose.orientation.y=rotation.y();armor.pose.orientation.z=rotation.z();armor.pose.orientation.w=rotation.w();
        output.armors.push_back(armor);
        detections.push_back({{"number",armor.number},{"type",armor.type},{"confidence",a.confidence},
          {"range_m",a.xyz_in_camera.norm()},{"rendered_color_refined",a.color_refined},{"detected_color",auto_aim::COLORS[a.color]},{"xyz_m",{a.xyz_in_camera.x(),a.xyz_in_camera.y(),a.xyz_in_camera.z()}}});
      }
      armor_pub_->publish(output);processed_++;if(observed) positive_++;
      json aim_point=nullptr;
      if(command.control && aimer_->debug_aim_point.valid && aimer_->debug_aim_point.xyza.allFinite()) {
        auto p=aimer_->debug_aim_point.xyza;aim_point={p[0],p[1],p[2]};
      }
      json status={{"backend","tongji_sp_vision_25"},{"upstream_commit","bd9f5e798fa3c6dd3b483ae6627796afb41c608d"},
        {"processed_images",processed_},{"pose_frames_displayed",positive_},{"image_size",{width_,height_}},
        {"image_age_wall_s",(now()-rclcpp::Time(msg->header.stamp)).seconds()},
        {"targets",detections},{"tracker_state",reference_ready ? state:"waiting_orientation"},
        {"profile",profile_},{"small_model_dimensions_mm",{cfg_["small_width_m"].as<double>()*1000,cfg_["small_height_m"].as<double>()*1000}},
        {"aim_control_candidate",command.control},{"yaw_rad",command.yaw},{"pitch_rad",command.pitch},
        {"yaw_rate_rad_s",yaw_rate},{"pitch_rate_rad_s",pitch_rate},
        {"predicted_aim_point_reference_m",aim_point},{"flight_time_s",command.control ? json(aimer_->debug_fly_time):json(nullptr)},
        {"image_stamp_ns",rclcpp::Time(msg->header.stamp).nanoseconds()},{"computed_stamp_ns",now().nanoseconds()},
        {"bullet_speed_mps",bullet_speed_},
        {"bullet_speed_source","configured_nominal"},{"orientation_mode",mode_},
        {"reference_frame",mode_=="tf" ? target_frame_ : (mode_=="fixed_camera" ? "fixed_camera_bench":"imu_aligned_reference")},
        {"simulation",simulation_},{"observed_armor",matched_observation},{"observation_age_s",observation_age},
        {"feedback_yaw_rad",feedback_ypr[0]},{"feedback_pitch_rad",feedback_ypr[1]},
        {"muzzle_origin_reference_m",{muzzle_origin.x(),muzzle_origin.y(),muzzle_origin.z()}},
        {"measured_feedback_fresh",feedback},{"shoot_candidate",shoot},{"hardware_command_sent",false},
        {"physical_target_accuracy_verified",false},{"range_units","m"},{"input_stale",false}};
      if(!targets.empty()) {auto x=targets.front().ekf_x();if(x.allFinite())status["tracked_state"]=std::vector<double>(x.data(),x.data()+x.size());}
      last_status_=status;publish_status(status);
      std_msgs::msg::String diagnostic;diagnostic.data=status.dump();aim_pub_->publish(diagnostic);
      draw(image,msg->header,armors,status,command,aim_point);
    } catch(const std::exception &e) {
      RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),2000,"Tongji processing failure: %s",e.what());
    }
  }
  void draw(const cv::Mat &image,const std_msgs::msg::Header &header,
            const std::list<auto_aim::Armor> &armors,const json &status,const io::Command &command,const json &aim_point) {
    double scale=std::min(1.,1280./image.cols);cv::Mat preview;
    cv::resize(image,preview,{int(image.cols*scale),int(image.rows*scale)});
    for(const auto &a:armors) {
      std::vector<cv::Point> points;for(auto p:a.points)points.emplace_back(cvRound(p.x*scale),cvRound(p.y*scale));
      cv::polylines(preview,std::vector<std::vector<cv::Point>>{points},true,{0,255,0},2);
      auto label=auto_aim::ARMOR_NAMES[a.name]+" "+std::to_string(int(a.confidence*100))+"% R="+cv::format("%.3fm",a.xyz_in_camera.norm());
      auto p=points.front();p.x=std::clamp(p.x,8,std::max(8,preview.cols-360));p.y=std::clamp(p.y,110,std::max(110,preview.rows-30));
      cv::putText(preview,label,p,cv::FONT_HERSHEY_SIMPLEX,.65,{0,255,0},2);
    }
    if(command.control && !aim_point.is_null()) {
      Eigen::Vector3d w(aim_point[0].get<double>(),aim_point[1].get<double>(),aim_point[2].get<double>());
      Eigen::Vector3d cam=r_cg_.transpose()*(solver_->R_gimbal2world().transpose()*(w-solver_->gimbal_position())-t_cg_);
      if(cam.z()>.01) {
        std::vector<cv::Point3f> p={{float(cam.x()),float(cam.y()),float(cam.z())}};std::vector<cv::Point2f> pixel;
        cv::projectPoints(p,cv::Vec3d(0,0,0),cv::Vec3d(0,0,0),cv_k_,cv_d_,pixel);
        if(!pixel.empty())cv::circle(preview,pixel[0]*scale,8,{255,255,0},2);
      }
    }
    cv::rectangle(preview,{0,0},{preview.cols,94},{20,20,20},-1);
    std::string title="TONGJI SP_VISION_25 / "+detector_type_+" | "+profile_+" | "+status["tracker_state"].get<std::string>();
    cv::putText(preview,title,{10,25},cv::FONT_HERSHEY_SIMPLEX,.65,{255,255,255},1);
    const auto model=cv::format("%.0fx%.0f mm",cfg_["small_width_m"].as<double>()*1000,cfg_["small_height_m"].as<double>()*1000);
    cv::putText(preview,mode_+" | "+model+" | nominal "+cv::format("%.1fm/s",bullet_speed_)+(simulation_ ? " | Gazebo computation":" | diagnostic output"),{10,54},cv::FONT_HERSHEY_SIMPLEX,.55,{0,200,255},1);
    auto angle=command.control ? cv::format("prediction/ballistics: yaw %.2f deg pitch %.2f deg (up negative)",command.yaw*180/CV_PI,command.pitch*180/CV_PI) : "waiting for a fresh, confirmed target";
    cv::putText(preview,angle,{10,82},cv::FONT_HERSHEY_SIMPLEX,.55,{100,255,100},1);
    if(image_pub_->get_subscription_count())image_pub_->publish(*cv_bridge::CvImage(header,"bgr8",preview).toImageMsg());
    if(jpeg_pub_->get_subscription_count()) {
      sensor_msgs::msg::CompressedImage m;m.header=header;m.format="jpeg";cv::imencode(".jpg",preview,m.data,{cv::IMWRITE_JPEG_QUALITY,85});jpeg_pub_->publish(m);
    }
  }
  std::string config_path_,mode_,profile_,color_,detector_type_,expected_type_;
  std::string target_frame_,gimbal_frame_,muzzle_frame_;bool simulation_=false;
  int64_t last_capture_ns_=-1;double last_detection_ros_=-1e10;
  std::unique_ptr<tf2_ros::Buffer>tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener>tf_listener_;
  YAML::Node cfg_;double bullet_speed_;int width_,height_;bool calibrated_=false;
  std::vector<double> expected_k_,expected_d_;cv::Mat cv_k_,cv_d_;
  Eigen::Matrix3d r_cg_;Eigen::Vector3d t_cg_;
  std::unique_ptr<auto_aim::YOLO11>yolo_;std::unique_ptr<auto_aim::Detector>traditional_;
  std::unique_ptr<auto_aim::Solver>solver_;std::unique_ptr<auto_aim::Tracker>tracker_;
  std::unique_ptr<auto_aim::Aimer>aimer_;std::unique_ptr<auto_aim::Shooter>shooter_;
  std::deque<std::pair<double,Eigen::Quaterniond>>imu_;
  Steady::time_point last_arrival_=Steady::now();
  int locked_color_=-1;
  size_t processed_=0,positive_=0;json last_status_;
  rclcpp::Publisher<auto_aim_interfaces::msg::Armors>::SharedPtr armor_pub_;
  rclcpp::Publisher<auto_aim_interfaces::msg::Target>::SharedPtr target_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr jpeg_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_,view_status_pub_,aim_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc,char **argv) {
 rclcpp::init(argc,argv);
 try {rclcpp::spin(std::make_shared<TongjiNode>());}
 catch(const std::exception &e) {std::cerr<<e.what()<<std::endl;rclcpp::shutdown();return 1;}
 rclcpp::shutdown();return 0;
}
