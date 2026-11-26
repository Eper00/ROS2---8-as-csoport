
#include <string>
#include <vector>

#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/object_color.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

namespace cell
{
    struct Rgba {
        float r, g, b, a;
    };

    constexpr Rgba kGrey{0.6f, 0.6f, 0.65f, 0.6f};
    constexpr Rgba kOrange{1.0f, 0.5f, 0.0f, 1.0f};
    constexpr Rgba kDark{0.2f, 0.2f, 0.2f, 1.0f};
    constexpr Rgba kBrown{0.55f, 0.4f, 0.25f, 1.0f};

    // ===== MÓDOSÍTVA: a szerszámgép mérete a kiírás szerint =====
    // Eredetileg a belső méret volt 20 cm (külső 24 cm). A kiírás 20x20x20 cm-es, 2 cm falvastagságú
    // kockát ír elő, ezért most a külső méret 20 cm, a belső 16 cm. A nyitott oldal a robot felé (-x) néz.
    // Machine tool: 20x20x20 cm cube with 2 cm walls (task specification), open towards the robot (-x)
    constexpr double kOuterSize = 0.20; // machine tool outer edge
    constexpr double kWall = 0.02;      // wall thickness
    constexpr double kInnerSize = kOuterSize - 2 * kWall;  // 16 cm
    // ===== MÓDOSÍTVA vége =====
    constexpr double kPart = 0.10;      // workpiece edge
    constexpr double kDrop = 0.30;      // conveyor is this much lower than the machine tool bottom

    // Layout (machine tool bottom-centre, conveyor centre/size)
    constexpr double kMtX = 0.70, kMtY = 0.0, kMtZ = 0.40;
    constexpr double kConvX = 0.0, kConvY = -0.55;
    constexpr double kConvLength = 1.0, kConvWidth = 0.30, kConvHeight = 0.08;

    moveit_msgs::msg::CollisionObject MakeBox(
        const std::string & id, double cx, double cy, double cz,
        double sx, double sy, double sz)
    {
        moveit_msgs::msg::CollisionObject o;
        o.id = id;
        o.header.frame_id = "world";
        o.operation = moveit_msgs::msg::CollisionObject::ADD;

        shape_msgs::msg::SolidPrimitive p;
        p.type = shape_msgs::msg::SolidPrimitive::BOX;
        p.dimensions.resize(3);
        p.dimensions[shape_msgs::msg::SolidPrimitive::BOX_X] = sx;
        p.dimensions[shape_msgs::msg::SolidPrimitive::BOX_Y] = sy;
        p.dimensions[shape_msgs::msg::SolidPrimitive::BOX_Z] = sz;

        geometry_msgs::msg::Pose pose;
        pose.position.x = cx;
        pose.position.y = cy;
        pose.position.z = cz;
        pose.orientation.w = 1.0;

        o.primitives.push_back(p);
        o.primitive_poses.push_back(pose);
        return o;
    }

    moveit_msgs::msg::ObjectColor MakeColor(const std::string & id, const Rgba & c)
    {
        moveit_msgs::msg::ObjectColor col;
        col.id = id;
        col.color.r = c.r;
        col.color.g = c.g;
        col.color.b = c.b;
        col.color.a = c.a;
        return col;
    }

    void Build(moveit::planning_interface::PlanningSceneInterface & psi)
    {
        const double h = kOuterSize / 2.0;
        const double inner_h = kInnerSize / 2.0;
        const double zc = kMtZ + h;
        const double conv_top = kMtZ - kDrop;

        // Keep the bottom wall's X coordinate unchanged.
        // ===== MÓDOSÍTVA (csak a komment): a hátsó fal a +x oldalon van, a -x oldal nyitott =====
        // The back wall sits on the +x edge; the -x side is open.
        // ===== MÓDOSÍTVA vége =====
        const double back_x = kMtX + inner_h + kWall / 2.0;
        const double left_y = kMtY + h - kWall / 2.0;
        const double right_y = kMtY - h + kWall / 2.0;

        std::vector<moveit_msgs::msg::CollisionObject> objects = {
            MakeBox("mt_bottom", kMtX, kMtY, kMtZ + kWall / 2, kOuterSize, kOuterSize, kWall),
            MakeBox("mt_top", kMtX, kMtY, kMtZ + kOuterSize - kWall / 2, kOuterSize, kOuterSize, kWall),
            MakeBox("mt_back", back_x, kMtY, zc, kWall, kOuterSize, kOuterSize - 2 * kWall),
            MakeBox("mt_left", kMtX, left_y, zc, kOuterSize, kWall, kOuterSize - 2 * kWall),
            MakeBox("mt_right", kMtX, right_y, zc, kOuterSize, kWall, kOuterSize - 2 * kWall),
            MakeBox("table", kMtX, kMtY, kMtZ / 2, kOuterSize, kOuterSize, kMtZ),
            MakeBox("conveyor", kConvX, kConvY, conv_top - kConvHeight / 2, kConvLength, kConvWidth, kConvHeight),
            MakeBox("workpiece", kMtX, kMtY, kMtZ + kOuterSize / 2, kPart, kPart, kPart)
        };

        std::vector<moveit_msgs::msg::ObjectColor> colors = {
            MakeColor("mt_bottom", kGrey),
            MakeColor("mt_top", kGrey),
            MakeColor("mt_back", kGrey),
            MakeColor("mt_left", kGrey),
            MakeColor("mt_right", kGrey),
            MakeColor("table", kBrown),
            MakeColor("conveyor", kDark),
            MakeColor("workpiece", kOrange)
        };

        psi.applyCollisionObjects(objects, colors);
    }

    void Reset(moveit::planning_interface::PlanningSceneInterface & psi)
    {
        psi.removeCollisionObjects({"workpiece"});
        psi.applyCollisionObjects({
            MakeBox("workpiece", kMtX, kMtY, kMtZ + kOuterSize / 2, kPart, kPart, kPart)
        }, {
            MakeColor("workpiece", kOrange)
        });
    }
}
