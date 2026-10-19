// Cella vizualizáció a KR 6 R900-2 feladathoz.
//
// Elemek (minden méret méterben, a "world" frame-ben):
//  - szerszámgép: 20x20x20 cm-es kocka, 2 cm falvastagság, a robot felé
//    néző (-x) oldala nyitott
//  - munkadarab: 10x10x10 cm-es kocka a szerszámgép közepén
//  - futószalag: téglatest, teteje 30 cm-rel a szerszámgép alja alatt
//  - asztal: a szerszámgép alatti állvány (ütközésvizsgálathoz is kell majd)
//
// A pozíciók paraméterből állíthatók, így a cella elrendezése a ciklusidő
// optimalizálásánál könnyen változtatható.

#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "rclcpp/rclcpp.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

using visualization_msgs::msg::Marker;
using visualization_msgs::msg::MarkerArray;

namespace
{
struct Rgba
{
  float r, g, b, a;
};

constexpr Rgba kGrey{0.6f, 0.6f, 0.65f, 0.6f};
constexpr Rgba kOrange{1.0f, 0.5f, 0.0f, 1.0f};
constexpr Rgba kDark{0.2f, 0.2f, 0.2f, 1.0f};
constexpr Rgba kBrown{0.55f, 0.4f, 0.25f, 1.0f};
}  // namespace

class CellScenePublisher : public rclcpp::Node
{
public:
  CellScenePublisher()
  : Node("cell_scene_publisher")
  {
    // Szerszámgép: a doboz aljának középpontja
    mt_x_ = declare_parameter("machine_tool.x", 0.55);
    mt_y_ = declare_parameter("machine_tool.y", 0.0);
    mt_z_ = declare_parameter("machine_tool.z", 0.40);
    // Futószalag középpontja (x, y) és mérete
    conv_x_ = declare_parameter("conveyor.x", 0.0);
    conv_y_ = declare_parameter("conveyor.y", -0.55);
    conv_length_ = declare_parameter("conveyor.length", 1.0);
    conv_width_ = declare_parameter("conveyor.width", 0.30);
    conv_height_ = declare_parameter("conveyor.height", 0.08);

    // transient_local: az RViz később indulva is megkapja az utolsó üzenetet
    auto qos = rclcpp::QoS(1).transient_local();
    pub_ = create_publisher<MarkerArray>("cell_markers", qos);

    publish();
    // Periodikus újraküldés, hogy a paraméterváltozások is látszódjanak
    timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {publish();});
  }

private:
  Marker makeBox(
    const std::string & ns, int id, double cx, double cy, double cz,
    double sx, double sy, double sz, const Rgba & c)
  {
    Marker m;
    m.header.frame_id = "world";
    m.header.stamp = now();
    m.ns = ns;
    m.id = id;
    m.type = Marker::CUBE;
    m.action = Marker::ADD;
    m.pose.position.x = cx;
    m.pose.position.y = cy;
    m.pose.position.z = cz;
    m.pose.orientation.w = 1.0;
    m.scale.x = sx;
    m.scale.y = sy;
    m.scale.z = sz;
    m.color.r = c.r;
    m.color.g = c.g;
    m.color.b = c.b;
    m.color.a = c.a;
    return m;
  }

  void publish()
  {
    get_parameter("machine_tool.x", mt_x_);
    get_parameter("machine_tool.y", mt_y_);
    get_parameter("machine_tool.z", mt_z_);
    get_parameter("conveyor.x", conv_x_);
    get_parameter("conveyor.y", conv_y_);
    get_parameter("conveyor.length", conv_length_);
    get_parameter("conveyor.width", conv_width_);
    get_parameter("conveyor.height", conv_height_);

    constexpr double kSize = 0.20;   // szerszámgép külső élhossza
    constexpr double kWall = 0.02;   // falvastagság
    constexpr double kPart = 0.10;   // munkadarab élhossza
    constexpr double kDrop = 0.30;   // futószalag ennyivel alacsonyabban

    const double h = kSize / 2.0;
    const double zc = mt_z_ + h;     // szerszámgép középpontjának magassága

    MarkerArray arr;
    int id = 0;

    // --- Szerszámgép falai (a -x oldal nyitott) ---
    // alja, teteje
    arr.markers.push_back(makeBox("machine_tool", id++, mt_x_, mt_y_, mt_z_ + kWall / 2,
      kSize, kSize, kWall, kGrey));
    arr.markers.push_back(makeBox("machine_tool", id++, mt_x_, mt_y_, mt_z_ + kSize - kWall / 2,
      kSize, kSize, kWall, kGrey));
    // hátsó fal (+x)
    arr.markers.push_back(makeBox("machine_tool", id++, mt_x_ + h - kWall / 2, mt_y_, zc,
      kWall, kSize, kSize - 2 * kWall, kGrey));
    // oldalfalak (+y, -y)
    arr.markers.push_back(makeBox("machine_tool", id++, mt_x_, mt_y_ + h - kWall / 2, zc,
      kSize, kWall, kSize - 2 * kWall, kGrey));
    arr.markers.push_back(makeBox("machine_tool", id++, mt_x_, mt_y_ - h + kWall / 2, zc,
      kSize, kWall, kSize - 2 * kWall, kGrey));

    // --- Asztal a szerszámgép alatt ---
    arr.markers.push_back(makeBox("table", 0, mt_x_, mt_y_, mt_z_ / 2,
      kSize, kSize, mt_z_, kBrown));

    // --- Munkadarab a szerszámgép belsejének közepén ---
    arr.markers.push_back(makeBox("workpiece", 0, mt_x_, mt_y_, mt_z_ + kWall + kPart / 2,
      kPart, kPart, kPart, kOrange));

    // --- Futószalag: teteje 30 cm-rel a szerszámgép alja alatt ---
    const double conv_top = mt_z_ - kDrop;
    arr.markers.push_back(makeBox("conveyor", 0, conv_x_, conv_y_, conv_top - conv_height_ / 2,
      conv_length_, conv_width_, conv_height_, kDark));

    pub_->publish(arr);
  }

  double mt_x_, mt_y_, mt_z_;
  double conv_x_, conv_y_, conv_length_, conv_width_, conv_height_;
  rclcpp::Publisher<MarkerArray>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CellScenePublisher>());
  rclcpp::shutdown();
  return 0;
}
