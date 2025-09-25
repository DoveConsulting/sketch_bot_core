
#include <sketch_bot_core/demo_panel.h>

namespace sketch_bot_core
{
DemoPanel::DemoPanel(QWidget * parent) 
    : rviz_common::Panel(parent),
      nh_{ std::make_shared<rclcpp::Node>("demo_panel") },
      rc_(), 
      ui_form_(new Ui::Form())
      
{
    ui_form_->setupUi(this);
    connect(ui_form_->home_pushButton, SIGNAL(clicked(bool)), this, SLOT(goHome(bool)));
    connect(ui_form_->import_gcode_pushButton, SIGNAL(clicked(bool)), this, SLOT(loadGcode(bool)));
    connect(ui_form_->set_sketch_origin_pushButton, SIGNAL(clicked(bool)), this, SLOT(setGcodeOrigin(bool)));
    connect(ui_form_->sketch_image_pushButton, SIGNAL(clicked(bool)), this, SLOT(sketchImage(bool)));


}

void DemoPanel::onInitialize()
{
    nh_ = this->getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();

    tf_buffer_ =
      std::make_unique<tf2_ros::Buffer>(nh_->get_clock());
    tf_listener_ =
      std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
}

DemoPanel::~DemoPanel()
{

}

void DemoPanel::setGcodeOrigin(bool clicked)
{
    (void)clicked;
    // gcode_.setOrigin(0.242, 0.003, 0.436);
    geometry_msgs::msg::TransformStamped t;
    try {
        // Gripper pose
        t = tf_buffer_->lookupTransform("base_link", "tool0", tf2::TimePointZero);
        double x = t.transform.translation.x;
        double y = t.transform.translation.y;
        double z = t.transform.translation.z;
        RCLCPP_INFO_STREAM(nh_->get_logger(), "Robot flange at: " << x << ", " << y << ", " <<z);
        gcode_.setOrigin(x, y, z);
   
    } catch (const tf2::TransformException & ex) {
        RCLCPP_INFO(nh_->get_logger(), "Could not transform %s to %s: %s", "base_link", "tool0", ex.what());
        return;
    }
    // gcode_.setOrigin(0.242, 0.003, 0.436);
}

void DemoPanel::loadGcode(bool clicked)
{
  (void)clicked;


    QString filename= QFileDialog::getOpenFileName(this, "Choose File");


   if(filename.isEmpty())
       return;

   gcode_file_path_ = filename.toStdString();
   RCLCPP_INFO_STREAM(nh_->get_logger(), "Loaded "<<gcode_file_path_);

  //  RCLCPP_INFO_STREAM(nh_->get_logger(), "Loaded "<<gcode_file_path_);


  // std::string package_share_directory = ament_index_cpp::get_package_share_directory("sketch_bot_core");
  // gcode_file_path_ = package_share_directory + "/gcode/apple.gcode";
  // RCLCPP_INFO_STREAM(nh_->get_logger(), "Loaded "<<gcode_file_path_);

}

void DemoPanel::sketchImage(bool clicked)
{
    (void)clicked;
    std::thread t = std::thread([this](){
      geometry_msgs::msg::PoseArray pose_array = gcode_.toPoseArray(gcode_file_path_);
      
      // geometry_msgs::msg::Pose target_pose_approach = rc_.createROSPoseMsg(0.242, 0.003, 0.536, 0.0, 0.0, 0.0);
      // if (!rc_.planToCartesianPose(target_pose_approach))
      // {
      //   RCLCPP_ERROR_STREAM(nh_->get_logger(),"Failed to plan to sketch origin");
      //   return;
      // }
        
      // rclcpp::sleep_for(std::chrono::milliseconds(1500));
      // rc_.executeTrajectory();
      // rclcpp::sleep_for(std::chrono::milliseconds(1500));


      if (!rc_.planCartesianPath(pose_array.poses))
      {
        RCLCPP_ERROR_STREAM(nh_->get_logger(),"Failed to plan sketch trajectory");
        return;
      }

      rclcpp::sleep_for(std::chrono::milliseconds(1500));
      rc_.executeTrajectory();
      RCLCPP_INFO_STREAM(nh_->get_logger(), "Sketch done!");
    });
    t.detach();
}

void DemoPanel::goHome(bool clicked)
{
    (void)clicked;
    std::thread t = std::thread([this](){
        RCLCPP_INFO(nh_->get_logger(), "Moving to home pose");
        std::vector<double> joints = {90.0, 34.0, -127.0, -2.0};
        rc_.planToJointPose(joints);
        rclcpp::sleep_for(std::chrono::milliseconds(100));
        rc_.executeTrajectory();

      rclcpp::sleep_for(std::chrono::milliseconds(1500));
      geometry_msgs::msg::Pose target_pose_approach = rc_.createROSPoseMsg(0.242, 0.003, 0.436, 0.0, 0.0, 0.0);
      if (!rc_.planToCartesianPose(target_pose_approach))
      {
        RCLCPP_ERROR_STREAM(nh_->get_logger(),"Failed to plan to sketch origin");
        return;
      }
      rc_.executeTrajectory();
      rclcpp::sleep_for(std::chrono::milliseconds(1500));

        RCLCPP_INFO(nh_->get_logger(), "At home pose");
    });
    t.detach();
}


void DemoPanel::save(rviz_common::Config config) const
{
    Panel::save(config);
}

void DemoPanel::load(const rviz_common::Config &conf)
{
    Panel::load(conf);
}

}

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(sketch_bot_core::DemoPanel, rviz_common::Panel)

