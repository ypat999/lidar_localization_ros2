#include <chrono>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <mutex>
#include <vector>

#include <pcl/registration/registration.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/ply_io.h>
#include <pcl/kdtree/kdtree_flann.h>

#include <tf2/transform_datatypes.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/utils.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include "lifecycle_msgs/msg/transition.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"

#include "lidar_localization/lidar_undistortion.hpp"

using namespace std::chrono_literals;

class PCLLocalization : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit PCLLocalization(const rclcpp::NodeOptions & options);

  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  CallbackReturn on_configure(const rclcpp_lifecycle::State &);
  CallbackReturn on_activate(const rclcpp_lifecycle::State &);
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &);
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &);
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state);
  CallbackReturn on_error(const rclcpp_lifecycle::State & state);

  void initializeParameters();
  void initializePubSub();
  void initializeRegistration();
  void initialPoseReceived(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);
  void mapReceived(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void odomReceived(const nav_msgs::msg::Odometry::ConstSharedPtr msg);
  void imuReceived(const sensor_msgs::msg::Imu::ConstSharedPtr msg);
  void cloudReceived(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void timerPublishPose();
  // void gnssReceived();

  tf2_ros::TransformBroadcaster broadcaster_;
  tf2_ros::StaticTransformBroadcaster static_broadcaster_;
  rclcpp::Clock clock_;
  tf2_ros::Buffer tfbuffer_;
  tf2_ros::TransformListener tflistener_;

  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::ConstSharedPtr
    initial_pose_sub_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
    pose_pub_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
    map_odom_pose_pub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr
    path_pub_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr
    initial_map_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::ConstSharedPtr
    map_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::ConstSharedPtr
    odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::ConstSharedPtr
    cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::ConstSharedPtr
    imu_sub_;

  rclcpp::TimerBase::SharedPtr pose_publish_timer_;

  boost::shared_ptr<pcl::Registration<pcl::PointXYZI, pcl::PointXYZI>> registration_;
  pcl::VoxelGrid<pcl::PointXYZI> voxel_grid_filter_;
  pcl::VoxelGrid<pcl::PointXYZI> map_downsample_filter_;
  geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr corrent_pose_with_cov_stamped_ptr_;
  nav_msgs::msg::Path::SharedPtr path_ptr_;
  sensor_msgs::msg::PointCloud2::ConstSharedPtr last_scan_ptr_;

  bool map_recieved_{false};
  bool initialpose_recieved_{false};

  // parameters
  std::string global_frame_id_;
  std::string odom_frame_id_;
  std::string base_frame_id_;
  std::string map_topic_;
  std::string registration_method_;
  double scan_max_range_;
  double scan_min_range_;
  double scan_period_;
  double initial_score_threshold_{2.0};   // 初始定位阈值（宽松）
  double ongoing_score_threshold_{0.1};   // 持续定位阈值（严格）
  // Per-axis fitness score thresholds（各轴独立阈值，默认与总阈值相同以保持向后兼容）
  double ongoing_score_threshold_x_{0.1};
  double ongoing_score_threshold_y_{0.1};
  double ongoing_score_threshold_z_{0.1};
  double ndt_resolution_;
  double ndt_step_size_;
  double transform_epsilon_;
  double voxel_leaf_size_;
  bool use_pcd_map_{false};
  std::string map_path_;
  bool set_initial_pose_{false};
  double initial_pose_x_;
  double initial_pose_y_;
  double initial_pose_z_;
  double initial_pose_qx_;
  double initial_pose_qy_;
  double initial_pose_qz_;
  double initial_pose_qw_;

  bool use_odom_{false};
  geometry_msgs::msg::Pose odom_at_localization_;  // odom->base pose at last successful localization
  bool use_imu_{false};
  bool enable_debug_{false};
  bool enable_map_odom_tf_{false};
  bool enable_timer_publishing{false};
  double pose_publish_frequency_{1.0};

  int ndt_num_threads_;
  int ndt_max_iterations_;

  // GICP-specific parameters
  double gicp_corr_dist_threshold_{5.0};
  double gicp_rotation_epsilon_{0.002};
  int gicp_k_correspondences_{20};
  int gicp_max_optimizer_iterations_{20};
  double gicp_epsilon_{0.01};

  // imu
  LidarUndistortion lidar_undistortion_;

  // New parameters for improved localization
  double displacement_threshold_{0.3};  // meters
  double search_radius_{3.0};           // meters
  int search_grid_size_{5};             // grid points per dimension
  bool enable_displacement_check_{true};
  bool enable_search_optimization_{true};
  double map_downsample_leaf_size_{2.0};  // meters
  double last_localization_x_{0.0};
  double last_localization_y_{0.0};
  double last_localization_z_{0.0};
  bool first_localization_done_{false};
  bool first_localization_attempted_{false};  // 独立标志：shouldUpdateLocalization 首次放行
  int initial_localization_accumulate_frames_{10};
  pcl::PointCloud<pcl::PointXYZI>::Ptr accumulated_cloud_ptr_{new pcl::PointCloud<pcl::PointXYZI>};
  int accumulated_frame_count_{0};
  
  // Odom-based displacement tracking（基于odom的位移累计）
  double accumulated_odom_distance_{0.0};
  
  // Time-based retry throttling（基于时间的重试限制）
  rclcpp::Time last_localization_attempt_time_;
  double min_localization_interval_{2.0};  // 最小重试间隔（秒）
  
  // Angle search optimization parameters
  bool enable_angle_search_{true};       // Enable angle search for better rotation convergence
  double angle_search_range_{0.349};     // Angle search range in radians (±20 degrees)
  int angle_search_steps_{9};            // Number of angle steps to try
  
  // Z-axis search parameters
  bool enable_z_axis_search_{false};     // Enable Z-axis search for all triggers
  
  // Dynamic score threshold mechanism
  double current_fitness_score_{std::numeric_limits<double>::max()};  // Track current fitness score
  double best_fitness_score_{0.0};                                    // Track minimum fitness score ever seen (inited to threshold in constructor)
  bool enable_dynamic_threshold_{true};  // Enable dynamic threshold mechanism
  double dynamic_threshold_factor_{2.0};  // Factor for dynamic threshold (new score must be <= current * factor)

  // 30s fitness 监控：记录最近一次配准结果（无论接受/拒绝），由定时器周期输出
  double last_fitness_score_{std::numeric_limits<double>::max()};
  bool has_last_fitness_{false};
  bool last_fitness_accepted_{false};
  std::string last_fitness_phase_{"none"};
  std::chrono::steady_clock::time_point last_fitness_time_{};
  rclcpp::TimerBase::SharedPtr fitness_log_timer_;
  
  // KdTree for target map (用于 per-axis fitness score 计算)
  pcl::KdTreeFLANN<pcl::PointXYZI>::Ptr target_kdtree_;

  // ===== Origin baseline precision landing (原点基准精准降落) =====
  // 时序（刻意保证）：
  // 1) 启动后先在原点半径内积累 N 帧点云（按 map->base TF 变换到 map 系合并，
  //    全分辨率不降采样）作为独立基准地图；积累期间挂起全局图初始定位，
  //    避免初始匹配中途修正 map->odom 导致基准帧位姿跳变、基准图重影；
  // 2) 基准就绪后再放行全局图定位（初始匹配/持续匹配照常，只是延后）；
  // 3) 若未攒满就离开原点半径，基准作废并立即恢复全局定位（定位不可长期缺位）；
  // 4) 返航进入 xy 半径后切换到基准地图以 1Hz 直接匹配，
  //    仅当误差低于本次进圈后的历史最低值时才更新 map->odom 静态TF。
  bool enable_origin_baseline_{false};
  int origin_baseline_frames_{10};          // 积累帧数（可配置）
  double origin_baseline_radius_{1.5};      // 原点触发半径（米，xy）
  double origin_baseline_match_interval_{1.0};  // 基准匹配周期（秒），默认1Hz
  double origin_baseline_score_threshold_{1.0};  // 降落匹配fitness上限，超过直接丢弃
  // 基准锚定坐标系：base_link（航点/控制点，与 /lio/robo/odom 的 child 一致，
  // 实测其方向与 TF 静态链 imu->livox_frame->base_link 相同，无 180° 歧义）。
  // 2026-09-20 坪上曾出现 map->odom 输出 180° 翻转：根因锁定为 launch 的
  // 恒等 map->odom 与 lidar_localization 修正值双发布 /tf_static 竞态
  // （已从 Livox_mid360_drone.py 注释掉恒等发布），并叠加坪上未起飞即误触发
  // 降落接管（已加 departed 武装门）与 >30°/1m 跳变护栏。
  std::string origin_baseline_base_frame_{"base_link"};
  std::string origin_baseline_pcd_path_{"/tmp/origin_baseline.pcd"};  // 基准就绪后落盘（map系），空串禁用
  pcl::PointCloud<pcl::PointXYZI>::Ptr origin_baseline_cloud_ptr_{
    new pcl::PointCloud<pcl::PointXYZI>};
  int origin_baseline_frame_count_{0};
  bool origin_baseline_ready_{false};
  bool origin_baseline_aborted_{false};     // 未攒满即离圈，本次运行放弃基准
  bool origin_baseline_departed_{false};    // 就绪后已至少离过一次圈（起飞），此后才允许降落匹配接管
  bool in_landing_zone_{false};
  double landing_best_fitness_{std::numeric_limits<double>::max()};
  bool has_last_baseline_match_time_{false};
  rclcpp::Time last_baseline_match_time_{0, 0, RCL_ROS_TIME};
  // 与基准匹配专用的配准实例（避免干扰主 registration_ 的全图target）
  boost::shared_ptr<pcl::Registration<pcl::PointXYZI, pcl::PointXYZI>> origin_registration_;

  // Helper methods
  // 返回 true 表示本帧已由基准逻辑接管（积累中挂起全局定位，
  // 或降落圈内已做基准匹配），主流程应跳过全局图匹配。
  // 内部自行将原始点云变换到锚定系(origin_baseline_base_frame)，不依赖主流程的 base_frame 变换
  bool processOriginBaseline(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg);
  // 单帧匹配：当前帧(锚定系)按本次解析的 map->anchor 变到 map 系作为源
  void runBaselineLandingMatch(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr & cloud_anchor,
    const tf2::Transform & map_to_anchor_cur, const rclcpp::Time & cloud_stamp);
  void createOriginRegistration();
  double calculateDisplacement(const geometry_msgs::msg::Pose& current_pose);
  bool shouldUpdateLocalization(const geometry_msgs::msg::Pose& current_pose);
  void computePerAxisFitnessScore(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& source_cloud,
    const Eigen::Matrix4f& transformation,
    double& fitness_x, double& fitness_y, double& fitness_z);
  void buildTargetKdTree();
  
  // Performance statistics methods
  void performanceTimerCallback();
  void fitnessLogTimerCallback();
  void addPerformanceStatistics(const std::string& method, double duration);
  
  struct SearchResult {
    Eigen::Matrix4f transformation;
    bool has_converged;
    double fitness_score;
    double fitness_score_x;  // per-axis: sum of squared dx
    double fitness_score_y;  // per-axis: sum of squared dy
    double fitness_score_z;  // per-axis: sum of squared dz
  };
  
  SearchResult searchOptimalTransformation(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_ptr,
    const Eigen::Matrix4f& initial_guess,
    bool search_z_axis);
    
  // Performance statistics variables
  rclcpp::TimerBase::SharedPtr performance_timer_;
  std::vector<double> icp_performance_stats_;
  std::vector<double> ndt_performance_stats_;
  std::mutex performance_stats_mutex_;
  
  // 参数运行时修改回调句柄
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_handler_;
};
