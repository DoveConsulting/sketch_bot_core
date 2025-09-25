#ifndef DEMO_WIDGET_H
#define DEMO_WIDGET_H

#ifndef Q_MOC_RUN
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker.hpp>
#endif

#include <rviz_common/panel.hpp>
#include <rviz_common/display_context.hpp>
#include <sketch_bot_core/ui_form.h>
#include <cmath>

#include "rclcpp/logging.hpp"
#include "rclcpp/rclcpp.hpp"
#include <sketch_bot_core/robot_control.h>
#include <sketch_bot_core/gcode.h>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include <QFile>
#include <QFileDialog>

namespace Ui
{
class Form;
}

namespace sketch_bot_core
{
class DemoPanel : public rviz_common::Panel
{
  Q_OBJECT
public:
  DemoPanel(QWidget* parent = 0);
  ~DemoPanel();
  // void onInitialize() override;
  void save(rviz_common::Config config) const override;
  void load(const rviz_common::Config &conf) override;

public Q_SLOTS:

protected Q_SLOTS:
  void goHome(bool clicked);
  void setGcodeOrigin(bool clicked);
  void loadGcode(bool clicked);
  void sketchImage(bool clicked);

private:
  void onInitialize() override;
  rclcpp::Node::SharedPtr nh_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  robot_control::RobotControl rc_;
  gcode::Gcode gcode_;
  std::string gcode_file_path_;

protected:
  Ui::Form* ui_form_;
 
};

}  // end 

#endif  //