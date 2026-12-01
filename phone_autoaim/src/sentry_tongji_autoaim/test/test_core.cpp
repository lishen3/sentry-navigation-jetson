#include "tasks/auto_aim/yolos/yolo11.hpp"
// Synthetic geometry/estimator/ballistics checks, not a physical firing test.
#include <gtest/gtest.h>
#include <fstream>
#include <filesystem>
#include <yaml-cpp/yaml.h>
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tools/trajectory.hpp"
#include "tasks/auto_aim/detector.hpp"

TEST(HsvLightbars, HueBoundariesAndLowSaturation) {
 const std::vector<std::pair<cv::Vec3b,auto_aim::Color>> cases={
   {{0,255,255},auto_aim::red},{{10,60,255},auto_aim::red},
   {{170,255,255},auto_aim::red},{{179,255,255},auto_aim::red},
   {{100,255,255},auto_aim::blue},{{130,60,255},auto_aim::blue},
   {{11,255,255},auto_aim::extinguish},{{99,255,255},auto_aim::extinguish},
   {{131,255,255},auto_aim::extinguish},{{169,255,255},auto_aim::extinguish},
   {{0,59,255},auto_aim::extinguish},{{120,59,255},auto_aim::extinguish},
   {{0,0,255},auto_aim::extinguish}};
 for(const auto &entry:cases) {
   cv::Mat hsv(1,1,CV_8UC3);hsv.at<cv::Vec3b>(0,0)=entry.first;
   EXPECT_EQ(auto_aim::hsv_lightbar_color(hsv,{{0,0}}),entry.second);
 }
}
TEST(HsvLightbars, EmptyAndTiedVotesDoNotBecomeRed) {
 cv::Mat hsv(1,3,CV_8UC3);
 hsv.at<cv::Vec3b>(0,0)={0,255,255};hsv.at<cv::Vec3b>(0,1)={120,255,255};hsv.at<cv::Vec3b>(0,2)={179,255,255};
 EXPECT_EQ(auto_aim::hsv_lightbar_color(hsv,{}),auto_aim::extinguish);
 EXPECT_EQ(auto_aim::hsv_lightbar_color(hsv,{{0,0},{1,0}}),auto_aim::extinguish);
 EXPECT_EQ(auto_aim::hsv_lightbar_color(hsv,{{0,0},{1,0},{2,0}}),auto_aim::red);
}
TEST(HsvLightbars, RoiRefinementUsesLocalColorsAndValueThreshold) {
 auto path=std::filesystem::temp_directory_path()/"sentry_hsv_roi_test.yaml";
 YAML::Node cfg;cfg["device"]="CPU";
 cfg["classify_model"]=(std::filesystem::path(__FILE__).parent_path().parent_path()/"vendor/tongji/assets/tiny_resnet.onnx").string();
 cfg["threshold"]=160.;cfg["max_angle_error"]=45.;cfg["min_lightbar_ratio"]=1.5;
 cfg["max_lightbar_ratio"]=20.;cfg["min_lightbar_length"]=8.;cfg["min_armor_ratio"]=1.;
 cfg["max_armor_ratio"]=5.;cfg["max_side_ratio"]=1.5;cfg["min_confidence"]=.7;cfg["max_rectangular_error"]=25.;
 cfg["use_hsv_preprocessing"]=true;
 {std::ofstream f(path);f<<cfg;}
 auto_aim::Detector detector(path.string(),false);
 cv::Mat image=cv::Mat::zeros(400,600,CV_8UC3);
 cv::rectangle(image,{250,160,8,70},{0,0,255},cv::FILLED);
 cv::rectangle(image,{360,160,8,70},{0,0,255},cv::FILLED);
 std::vector<cv::Point2f> points={{254,160},{364,160},{364,229},{254,229}};
 auto_aim::Armor plate(13,.99f,cv::boundingRect(points),points);
 ASSERT_TRUE(detector.detect(plate,image));
 for(std::size_t i=0;i<points.size();i++)EXPECT_LT(cv::norm(plate.points[i]-points[i]),2.);
}

static std::string config() {
 auto path=std::filesystem::temp_directory_path()/"sentry_tongji_synthetic_test.yaml";
 std::ofstream f(path);f<<R"(
R_gimbal2imubody: [1,0,0,0,1,0,0,0,1]
R_camera2gimbal: [0,0,1,-1,0,0,0,-1,0]
t_camera2gimbal: [0,0,0]
camera_matrix: [1800,0,1544,0,1800,1032,0,0,1]
distort_coeffs: [-0.08,0.15,0.0002,-0.0002,-0.05]
small_width_m: 0.110
small_height_m: 0.060
big_width_m: 0.225
big_height_m: 0.055
armor_pitch_deg: 0
single_plate_mode: true
enemy_color: red
min_detect_count: 5
max_temp_lost_count: 3
outpost_max_temp_lost_count: 5
max_frame_dt: 0.5
yaw_offset: 0
pitch_offset: 0
comming_angle: 60
leaving_angle: 20
high_speed_delay_time: 0.015
low_speed_delay_time: 0.015
decision_speed: 8
first_tolerance: 3
second_tolerance: 2
judge_distance: 2
auto_fire: true
)";f.close();return path.string();
}
static auto_aim::Armor observation(auto_aim::Solver &s,double x,double y,double z) {
 auto points=s.reproject_armor({x,y,z},0,auto_aim::small,auto_aim::four);
 return auto_aim::Armor(13,.99f,cv::boundingRect(points),points);
}
TEST(TongjiCore, PhoneGeometryPnPInOpticalMeters) {
 auto_aim::Solver s(config());
 for(double d:{.5,1.,3.}) {
  auto a=observation(s,d,.08,.04);s.solve(a);
  EXPECT_NEAR(a.xyz_in_world.x(),d,.001);
  EXPECT_NEAR(a.xyz_in_world.y(),.08,.001);
  EXPECT_NEAR(a.xyz_in_camera.z(),d,.001);
 }
}
TEST(TongjiCore, TrackingPredictionAndBallisticAimAtTenHz) {
 auto path=config();auto_aim::Solver s(path);auto_aim::Tracker tracker(path,s);auto_aim::Aimer aimer(path);
 auto t=std::chrono::steady_clock::now();std::list<auto_aim::Target> targets;
 double y=0;
 for(int i=0;i<30;i++) {
  y=.2*i*.1;std::list<auto_aim::Armor> armors={observation(s,3,y,0)};
  targets=tracker.track(armors,t+std::chrono::milliseconds(i*100));
 }
 ASSERT_EQ(tracker.state(),"tracking");ASSERT_FALSE(targets.empty());
 auto command=aimer.aim(targets,t+std::chrono::milliseconds(2900),20,false);
 ASSERT_TRUE(command.control);ASSERT_TRUE(aimer.debug_aim_point.valid);
 EXPECT_TRUE(std::isfinite(command.yaw));EXPECT_TRUE(std::isfinite(command.pitch));
 EXPECT_GT(aimer.debug_aim_point.xyza[1],y+.005);
 EXPECT_LT(command.pitch,0); // upward gravity compensation in Tongji convention
 std::list<auto_aim::Armor> empty;
 tracker.track(empty,t+std::chrono::milliseconds(3600));
 EXPECT_EQ(tracker.state(),"lost");
}
TEST(TongjiCore, GravityTrajectoryAndUnreachableTarget) {
 tools::Trajectory flat(20,3,0);ASSERT_FALSE(flat.unsolvable);
 EXPECT_GT(flat.pitch,0);EXPECT_NEAR(flat.fly_time,.15,.003);
 tools::Trajectory far(20,1000,0);EXPECT_TRUE(far.unsolvable);
}
TEST(TongjiCore, SingleAndTwoPlateAssociation) {
 auto_aim::Solver s(config());auto a=observation(s,3,.1,0);s.solve(a);
 for(int count:{1,2}) {
  Eigen::VectorXd covariance=Eigen::VectorXd::Ones(11);
  auto_aim::Target target(a,std::chrono::steady_clock::now(),.2,count,covariance);
  EXPECT_NO_THROW(target.update(a));
  EXPECT_TRUE(target.ekf_x().allFinite());
  EXPECT_EQ(target.armor_xyza_list().size(),count);
  EXPECT_EQ(target.last_id,0);
 }
}
TEST(TongjiCore, StandaloneBoardDoesNotOrbitAnInventedRobotCenter) {
 auto path=config();auto_aim::Solver solver(path);auto a=observation(solver,3,.05,0);solver.solve(a);
 auto t=std::chrono::steady_clock::time_point(std::chrono::seconds(10));
 Eigen::VectorXd covariance{{1,64,1,64,1,64,.4,100,0,0,0}};
 auto_aim::Target target(a,t,0.,1,covariance);
 // A planar PnP normal is noisy even when the measured plate center is fixed.
 for(int i=1;i<=30;++i) {
  a.ypr_in_world[0]=.15*std::sin(i*2.);
  target.predict(t+std::chrono::milliseconds(i*100));target.update(a);
 }
 EXPECT_FALSE(target.diverged());EXPECT_TRUE(target.convergened());
 auto_aim::Aimer aimer(path);
 auto current=aimer.aim({target},t+std::chrono::seconds(3),20,true,.08);
 ASSERT_TRUE(current.control);auto point=aimer.debug_aim_point.xyza;
 auto future_aimer=aimer;
 auto future=future_aimer.aim({target},t+std::chrono::seconds(3),20,true,.13);
 ASSERT_TRUE(future.control);
 EXPECT_NEAR((future.yaw-current.yaw)/.05,0.,1e-6);
 EXPECT_NEAR((future.pitch-current.pitch)/.05,0.,1e-6);
 EXPECT_LT((aimer.debug_aim_point.xyza-point).norm(),1e-12);
 EXPECT_NEAR(point[0],3.,.001);EXPECT_NEAR(point[1],.05,.001);
}
TEST(TongjiCore, ShooterNeedsFeedbackAlignmentAndConfirmedCommand) {
 auto path=config();auto_aim::Solver s(path);auto_aim::Tracker tracker(path,s);
 auto_aim::Aimer aimer(path);auto_aim::Shooter shooter(path);
 auto t=std::chrono::steady_clock::now();std::list<auto_aim::Target> targets;
 for(int i=0;i<8;i++) {std::list<auto_aim::Armor> a={observation(s,3,0,0)};targets=tracker.track(a,t+std::chrono::milliseconds(100*i));}
 auto command=aimer.aim(targets,t+std::chrono::milliseconds(700),20,false);
 ASSERT_TRUE(command.control);
 EXPECT_FALSE(shooter.shoot({false,false,0,0},aimer,targets,{0,0,0}));
 EXPECT_FALSE(shooter.shoot(command,aimer,targets,{1.,0,0}));
 EXPECT_FALSE(shooter.shoot(command,aimer,targets,{command.yaw,1.,0}));
 EXPECT_TRUE(shooter.shoot(command,aimer,targets,{command.yaw,command.pitch,0}));
}

TEST(TongjiCore, MovingGimbalTranslationAndRotationPnP) {
 auto_aim::Solver s(config());
 const Eigen::Vector3d position(1.2,-.8,.3);
 s.set_gimbal_position(position);
 s.set_R_gimbal2world(Eigen::Quaterniond(Eigen::AngleAxisd(.4,Eigen::Vector3d::UnitZ())));
 Eigen::Vector3d world=position+s.R_gimbal2world()*Eigen::Vector3d(3,.1,.2);
 auto a=observation(s,world.x(),world.y(),world.z());s.solve(a);
 EXPECT_LT((a.xyz_in_world-world).norm(),.001);
 EXPECT_NEAR(a.xyz_in_camera.z(),3,.001);
 EXPECT_LT(s.oupost_reprojection_error(a,0),.01);
}
TEST(TongjiCore, SimulationAgeAndMuzzleOriginAreTranslationInvariant) {
 auto path=config();auto_aim::Solver a(path),b(path);
 Eigen::Vector3d offset(8,-4,.3);b.set_gimbal_position(offset);
 auto_aim::Tracker ta(path,a),tb(path,b);auto_aim::Aimer aa(path),ab(path);
 auto epoch=std::chrono::steady_clock::time_point(std::chrono::seconds(10));
 std::list<auto_aim::Target> xa,xb;double y=0;
 for(int i=0;i<20;i++) {
  y=i*.02;auto t=epoch+std::chrono::milliseconds(i*100);
  std::list<auto_aim::Armor> ma={observation(a,3,y,0)},mb={observation(b,3+offset.x(),y+offset.y(),offset.z())};
  xa=ta.track(ma,t);xb=tb.track(mb,t);
 }
 auto t=epoch+std::chrono::milliseconds(1900);
 auto ca=aa.aim(xa,t,20,true,.04,Eigen::Vector3d(.22,0,0));
 auto cb=ab.aim(xb,t,20,true,.04,offset+Eigen::Vector3d(.22,0,0));
 ASSERT_TRUE(ca.control);ASSERT_TRUE(cb.control);
 EXPECT_NEAR(ca.yaw,cb.yaw,.0002);EXPECT_NEAR(ca.pitch,cb.pitch,.0002);
 EXPECT_NEAR(aa.debug_fly_time,ab.debug_fly_time,.0002);
 EXPECT_LT(ab.debug_fly_time,.3);EXPECT_GT(ab.debug_aim_point.xyza[1],offset.y()+y);
 EXPECT_LT(ab.debug_aim_point.xyza[1],offset.y()+y+.2);
}

TEST(TongjiCore, RenderedColorRequiresTwoBrightConsistentLightbars) {
 cv::Mat image=cv::Mat::zeros(100,160,CV_8UC3);
 std::vector<cv::Point2f> points={{30,20},{130,20},{130,80},{30,80}};
 EXPECT_EQ(auto_aim::rendered_lightbar_color(image,points),auto_aim::extinguish);
 cv::line(image,points[0],points[3],{230,30,5},5);
 EXPECT_EQ(auto_aim::rendered_lightbar_color(image,points),auto_aim::extinguish);
 cv::line(image,points[1],points[2],{230,30,5},5);
 EXPECT_EQ(auto_aim::rendered_lightbar_color(image,points),auto_aim::blue);
 cv::line(image,points[1],points[2],{5,30,230},5);
 EXPECT_EQ(auto_aim::rendered_lightbar_color(image,points),auto_aim::extinguish);
 image.setTo(cv::Scalar(50,10,5));
 EXPECT_EQ(auto_aim::rendered_lightbar_color(image,points),auto_aim::extinguish);
 image.setTo(cv::Scalar(200,200,200));
 EXPECT_EQ(auto_aim::rendered_lightbar_color(image,points),auto_aim::extinguish);
}

#if !SENTRY_WITH_OPENVINO
TEST(JetsonCpu, ClassifierRunsOnnxAndUnsupportedBackendFailsClearly) {
 auto path=std::filesystem::temp_directory_path()/"sentry_jetson_classifier_test.yaml";
 YAML::Node cfg;
 cfg["classify_model"]=(std::filesystem::path(__FILE__).parent_path().parent_path()/"vendor/tongji/assets/tiny_resnet.onnx").string();
 {std::ofstream file(path);file<<cfg;}
 auto_aim::Classifier classifier(path.string());
 std::vector<cv::Point2f> points={{0,0},{32,0},{32,32},{0,32}};
 auto_aim::Armor armor(13,.99f,cv::boundingRect(points),points);
 armor.pattern=cv::Mat(32,32,CV_8UC3,cv::Scalar(127,127,127));
 EXPECT_NO_THROW(classifier.classify(armor));
 EXPECT_TRUE(std::isfinite(armor.confidence));
 EXPECT_GT(armor.confidence,0.);EXPECT_LE(armor.confidence,1.);
 EXPECT_THROW(classifier.ovclassify(armor),std::runtime_error);
 std::filesystem::remove(path);
}
#endif
