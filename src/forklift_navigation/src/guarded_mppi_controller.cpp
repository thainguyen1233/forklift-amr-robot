// SPDX-License-Identifier: Apache-2.0
// MPPI lifecycle/optimizer sequencing follows Nav2 1.1.20, copyright (c) 2022
// Samsung Research America, @artofnothingness Alexey Budyakov (Apache-2.0).
#include <chrono>
#include <nav2_core/exceptions.hpp>
#include <nav2_util/node_utils.hpp>
#include <nav2_mppi_controller/controller.hpp>
#include <pluginlib/class_list_macros.hpp>
#include "forklift_navigation/route_guard.hpp"

namespace forklift_navigation {
// Opt-in MPPI adapter for a fixed, approved route. A blocked reference is a
// failure, never permission for MPPI to choose an alternate local route.
class GuardedMPPIController : public nav2_mppi_controller::MPPIController {
  using Base=nav2_mppi_controller::MPPIController;
  static constexpr double corridor_=0.12;
  // Quay tại chỗ sửa góc cuối đường (03/11/2026 xe thật, bánh cao su skid-steer): trần cũ
  // 0,18 rad/s ~ 1 rad/s mỗi bánh -> cả 4 bánh stall, "Failed to make progress" 4 lần ở
  // REFINE_PICK. Teleop 0,6 rad/s (~3,2 rad/s bánh) quay đều. Sàn 0,45, trần 0,60 (= max_wz
  // của command gate). Phanh khi góc còn lại < quãng trượt đo được w²/(2a), a ~ gia tốc góc
  // velocity smoother 1,2 rad/s² (navigation_real smoother_accel). 03/11 00:45 nạp max_duty
  // 1,0: đủ lực ở tốc độ thấp hơn, quay nhanh thì lố góc do trễ Wi-Fi -> 0,35-0,45 như Spin.
  // Chưa hiệu chuẩn.
  // 12/11/2026 (người dùng yêu cầu): đổi thành tham số <plugin>.rotate_*; mặc định = giá trị cũ
  // (SIM không đổi). Xe thật (navigation.launch.py, amcl_profile real) đặt riêng, xem bên dưới.
  double rotate_min_{0.35},rotate_max_{0.45},rotate_decel_{1.2};
  // rotate_lag_ (s): trễ lệnh tới bánh (Wi-Fi + smoother + ramp firmware). Quãng trôi sau khi
  // ngắt = w²/(2a) + w*lag. Log 12/11 (17:35, 22:25): chỉ tính w²/(2a) ~ 0,05 rad trong khi xe
  // thật trôi 0,12-0,16 rad (Spin đo) -> lố, quay ngược, lố tiếp -> lắc 2-3 lần tới "Failed to make
  // progress". 0 = như cũ. settle_tolerance_: còn lệch hơn mức này thì quay sửa tiếp (cũ 0,045).
  // max_corrections_: số lượt quay tối đa mỗi lần sửa góc; hết lượt mà vẫn lệch thì chấp nhận,
  // MPPI bám đường tiếp (tự chỉnh góc khi chạy). 0 = không giới hạn như cũ.
  double rotate_lag_{0.},settle_tolerance_{0.045};
  int max_corrections_{0},corrections_{0};
  // Hết lượt sửa góc thì không kích hoạt lại cho tới đường mới (setPlan), tránh vòng
  // BRAKE -> ROTATE -> bỏ -> BRAKE ngay chu kỳ sau khi xe vẫn đứng trong bán kính điểm cuối.
  bool heading_given_up_{false};
  enum Mode {TRACK,BRAKE,ROTATE,SETTLE};
  Mode mode_{TRACK};
  double target_yaw_{0.};
  geometry_msgs::msg::PoseStamped final_goal_;
  bool reset_after_recovery_{false};
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,std::string name,
    const std::shared_ptr<tf2_ros::Buffer> tf,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override {
    Base::configure(parent,name,tf,costmap_ros);
    auto node=parent.lock();
    auto get=[&](const std::string & key,double fallback) {
      nav2_util::declare_parameter_if_not_declared(node,name+"."+key,rclcpp::ParameterValue(fallback));
      return node->get_parameter(name+"."+key).as_double();
    };
    rotate_min_=get("rotate_min",rotate_min_);rotate_max_=get("rotate_max",rotate_max_);
    rotate_decel_=get("rotate_decel",rotate_decel_);rotate_lag_=get("rotate_lag",rotate_lag_);
    settle_tolerance_=get("rotate_settle_tolerance",settle_tolerance_);
    nav2_util::declare_parameter_if_not_declared(node,name+".rotate_max_corrections",rclcpp::ParameterValue(max_corrections_));
    max_corrections_=node->get_parameter(name+".rotate_max_corrections").as_int();
    if(!(rotate_min_>0. && rotate_max_>=rotate_min_ && rotate_decel_>0. && rotate_lag_>=0. && settle_tolerance_>0.))
      throw std::runtime_error("GuardedMPPIController: invalid rotate_* parameters");
    RCLCPP_INFO(logger_,"Guarded MPPI rotate %.2f-%.2f rad/s, decel %.2f, lag %.2f s, tolerance %.3f rad, max corrections %d",
      rotate_min_,rotate_max_,rotate_decel_,rotate_lag_,settle_tolerance_,max_corrections_);
  }

  void setPlan(const nav_msgs::msg::Path & path) override {
    mode_=TRACK;reset_after_recovery_=false;heading_given_up_=false;
    if(!path.poses.empty()) {final_goal_=path.poses.back();final_goal_.header=path.header;}
    reset();  // Do not warm-start a new FollowPath leg with the previous gear.
    Base::setPlan(path);
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,const geometry_msgs::msg::Twist & speed,
    nav2_core::GoalChecker * checker) override {
    const auto started=std::chrono::steady_clock::now();
    if(reset_after_recovery_ || clock_->now()-last_time_called_>rclcpp::Duration::from_seconds(reset_period_)) {
      reset();reset_after_recovery_=false;
    }
    last_time_called_=clock_->now();
    std::lock_guard<std::mutex> parameters_lock(*parameters_handler_->getLock());
    const auto reference=path_handler_.transformPath(pose);
    auto * map=costmap_ros_->getCostmap();
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> costmap_lock(*map->getMutex());
    const auto footprint=costmap_ros_->getRobotFootprint();
    if(reference.poses.empty() || !path_collision_free(route_prefix(reference,.45),map,footprint))
      throw nav2_core::PlannerException("MPPI approved reference blocked; no detour allowed");
    if(route_distance(pose.pose.position.x,pose.pose.position.y,reference)>corridor_)
      throw nav2_core::PlannerException("MPPI robot outside approved route corridor");

    // A cusp uses inversion tolerance, but the final goal needs the stricter
    // goal-checker position tolerance before an in-place heading correction.
    // Rotating too early at a final goal can strand a lateral position error.
    auto goal=final_goal_;goal.header.stamp=reference.header.stamp;
    geometry_msgs::msg::PoseStamped local_goal;
    try {local_goal=tf_buffer_->transform(goal,reference.header.frame_id);}
    catch(const tf2::TransformException & error) {throw nav2_core::PlannerException(error.what());}
    const auto & end=reference.poses.back().pose.position;
    const bool final_endpoint=std::hypot(end.x-local_goal.pose.position.x,end.y-local_goal.pose.position.y)<.001;
    double correction_radius=.07;
    if(final_endpoint) {
      geometry_msgs::msg::Pose tolerance;geometry_msgs::msg::Twist velocity_tolerance;
      correction_radius=checker && checker->getTolerances(tolerance,velocity_tolerance) && tolerance.position.x>0. ?
        std::min(correction_radius,.8*tolerance.position.x):.02;
    }
    double heading_error=0.;
    if(mode_==TRACK && !heading_given_up_ && endpoint_heading_correction(pose.pose,reference,heading_error,correction_radius)) {
      target_yaw_=tf2::getYaw(reference.poses.back().pose.orientation);mode_=BRAKE;corrections_=0;
      RCLCPP_INFO(logger_,"MPPI endpoint heading recovery: brake before correcting %.3f rad",heading_error);
    }
    if(mode_!=TRACK) {
      geometry_msgs::msg::TwistStamped command;command.header=pose.header;command.header.stamp=clock_->now();
      const double error=wrap_angle(target_yaw_-tf2::getYaw(pose.pose.orientation));
      if(mode_==BRAKE) {
        if(std::hypot(speed.linear.x,speed.linear.y)<.008 && std::abs(speed.angular.z)<.02)mode_=ROTATE;
        return command;
      }
      if(mode_==SETTLE) {
        if(std::abs(speed.angular.z)<.015) {
          if(std::abs(error)>settle_tolerance_ && (max_corrections_<=0 || corrections_<max_corrections_))mode_=ROTATE;
          else {
            mode_=TRACK;reset_after_recovery_=true;
            if(std::abs(error)>settle_tolerance_)heading_given_up_=true;
            if(std::abs(error)>settle_tolerance_)
              RCLCPP_WARN(logger_,"MPPI endpoint heading: %d corrections used, %.3f rad left; resume selected path",corrections_,error);
            else RCLCPP_INFO(logger_,"MPPI endpoint heading recovered; resume selected path");
          }
        }
        return command;
      }
      // Quãng trượt theo vận tốc góc ĐO được: lúc mới bắt đầu ~0 nên vẫn quay, càng nhanh thì
      // phanh càng sớm; sai lệch còn lại > 0,045 rad thì SETTLE cho quay tiếp lần nữa.
      const double w=std::abs(speed.angular.z);
      const double coast=w*w/(2.*rotate_decel_)+w*rotate_lag_;
      if(std::abs(error)<std::max(.02,coast)){mode_=SETTLE;++corrections_;return command;}
      command.twist.angular.z=std::copysign(std::clamp(1.2*std::abs(error),rotate_min_,rotate_max_),error);
      nav_msgs::msg::Path sweep;sweep.header=pose.header;sweep.poses.push_back(pose);
      for(int i=1;i<=12;++i) {
        auto point=pose;
        point.pose.orientation=heading(tf2::getYaw(pose.pose.orientation)+command.twist.angular.z*.05*i);
        sweep.poses.push_back(point);
      }
      if(!path_collision_free(sweep,map,footprint))
        throw nav2_core::PlannerException("MPPI endpoint heading recovery footprint collision");
      return command;
    }

    auto command=optimizer_.evalControl(pose,speed,reference,checker);
    if(!limit_route_command(command.twist))
      throw nav2_core::PlannerException("MPPI command is nonfinite or requests lateral travel");
    const auto trajectory=optimizer_.getOptimizedTrajectory();
    nav_msgs::msg::Path prediction;prediction.header=reference.header;
    prediction.poses.push_back(pose);
    for(size_t i=0;i<trajectory.shape(0);++i) {
      const double x=trajectory(i,0),y=trajectory(i,1),yaw=trajectory(i,2);
      if(!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw) ||
        route_distance(x,y,reference)>corridor_)
        throw nav2_core::PlannerException("MPPI prediction outside approved route corridor");
      geometry_msgs::msg::PoseStamped p;p.header=reference.header;
      p.pose.position.x=x;p.pose.position.y=y;p.pose.orientation=heading(yaw);
      prediction.poses.push_back(p);
    }
    if(!path_collision_free(prediction,map,footprint))
      throw nav2_core::PlannerException("MPPI selected prediction footprint collision");
    if(visualize_)visualize(reference);
    const double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();
    RCLCPP_INFO_THROTTLE(logger_,*clock_,1000,"Guarded MPPI compute %.3f ms",ms);
    return command;
  }
};
}  // namespace forklift_navigation
PLUGINLIB_EXPORT_CLASS(forklift_navigation::GuardedMPPIController,nav2_core::Controller)
