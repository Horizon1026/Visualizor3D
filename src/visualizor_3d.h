#ifndef _SLAM_UTILITY_3D_VISUALIZOR_H_
#define _SLAM_UTILITY_3D_VISUALIZOR_H_

#include "3d_gaussian.h"
#include "basic_type.h"
#include "datatype_image.h"
#include "glad.h"
#include "slam_log_reporter.h"

#include "stdbool.h"
#include "stdio.h"
#include "stdlib.h"
#include "string.h"
#include "time.h"

namespace slam_visualizor {

using namespace slam_utility;

struct CameraView {
    Quat q_wc = Quat(1, -1, 0, 0).normalized();
    Vec3 p_wc = Vec3(0, -100, 0);
    float fx = 4000.0f;
    float fy = 4000.0f;
    float cx = 400.0f;
    float cy = 400.0f;
};

/* All basic items' type. */
struct PointType {
    Vec3 p_w = Vec3::Zero();
    RgbPixel color = RgbColor::kWhite;
    int32_t radius = 1;
    float alpha = 1.0f;
};
struct LineType {
    Vec3 p_w_i = Vec3::Zero();
    Vec3 p_w_j = Vec3::Zero();
    RgbPixel color = RgbColor::kWhite;
    float alpha = 1.0f;
};
struct DashedLineType {
    Vec3 p_w_i = Vec3::Zero();
    Vec3 p_w_j = Vec3::Zero();
    int32_t dot_step = 5;
    RgbPixel color = RgbColor::kWhite;
    float alpha = 1.0f;
};
struct PoseType {
    Vec3 p_wb = Vec3::Zero();
    Quat q_wb = Quat::Identity();
    float scale = 1.0f;
    float alpha = 1.0f;
};
struct EllipseType {
    Vec3 p_w = Vec3::Zero();
    Mat3 cov = Mat3::Identity();
    RgbPixel color = RgbColor::kCyan;
    float alpha = 1.0f;
};
struct CameraPoseType {
    Vec3 p_wc = Vec3::Zero();
    Quat q_wc = Quat::Identity();
    float scale = 1.0f;
    float alpha = 1.0f;
};

/* Definition of window. */
struct VisualizorWindow3D {
    GLFWwindow *glfw_window = nullptr;
    GLuint texture_id = 0;  // Non-owning selection of image_texture or color_texture.
    GLuint image_texture = 0;
    // Keep the complete GPU renderer per window/context. Sharing mutable buffers
    // between GLFW contexts caused intermittent primitive corruption.
    GLuint scene_program = 0;
    GLuint oit_composite_program = 0;
    GLuint text_program = 0;
    GLuint scene_vbo = 0;
    GLuint text_vbo = 0;
    GLuint text_texture = 0;
    GLuint scene_vao = 0;
    GLuint text_vao = 0;
    GLuint fbo = 0;
    GLuint oit_fbo = 0;
    GLuint color_texture = 0;
    GLuint oit_accum_texture = 0;
    GLuint depth_rbo = 0;
    int32_t fbo_width = 0;
    int32_t fbo_height = 0;
};

/* All advanced items' type. */

/* Class Visualizor3D 3D Declaration. */
class Visualizor3D {

public:
    virtual ~Visualizor3D() = default;
    static Visualizor3D &GetInstance();

    // Render all basic items.
    static void Refresh(const std::string &window_title, const int32_t delay_ms = 0);
    // Render all basic items by gpu depth buffer based pipeline.
    static void RefreshByGpu(const std::string &window_title, const int32_t delay_ms = 0);
    // Render all 3d gaussians. Basic item 'strings' will also be rendered.
    static void Refresh3DGaussians(const std::string &window_title, const int32_t delay_ms = 0);

    // Support for interface.
    template <typename T>
    static bool ShowImage(const std::string &window_title, const T &image, bool resizable = false);
    static void WaitKey(int32_t delay_ms);
    static bool ShouldQuit();
    static void Clear();
    static void WindowList();

    // Reference for member variables.
    static std::map<std::string, VisualizorWindow3D> &windows() { return windows_; }
    static CameraView &camera_view() { return camera_view_; }
    static std::vector<PointType> &points() { return points_; }
    static std::vector<LineType> &lines() { return lines_; }
    static std::vector<DashedLineType> &dashed_lines() { return dashed_lines_; }
    static std::vector<PoseType> &poses() { return poses_; }
    static std::vector<EllipseType> &ellipses() { return ellipses_; }
    static std::vector<CameraPoseType> &camera_poses() { return camera_poses_; }
    static std::vector<std::string> &strings() { return strings_; }
    static std::vector<Gaussian3D> &gaussians_3d() { return gaussians_3d_; }

private:
    Visualizor3D() = default;

    // Support for rendering each basic type of items.
    static void RefreshLine(const LineType &line, RgbImage &show_image);
    static void RefreshDashedLine(const DashedLineType &line, RgbImage &show_image);
    static void RefreshPoint(const PointType &point, RgbImage &show_image);
    static void RefreshPose(const PoseType &pose, RgbImage &show_image);
    static void RefreshEllipse(const EllipseType &ellipse, RgbImage &show_image);
    static void RefreshCameraPose(const CameraPoseType &camera_pose, RgbImage &show_image);

    // Callback functions.
    static void ErrorCallback(int32_t error, const char *description);
    static void KeyboardCallback(GLFWwindow *window, int32_t key, int32_t scan_code, int32_t action, int32_t mods);
    static void ScrollCallback(GLFWwindow *window, double xoffset, double yoffset);
    static void MouseButtonCallback(GLFWwindow *window, int32_t button, int32_t action, int32_t mods);
    static void CursorPosCallback(GLFWwindow *window, double xpos, double ypos);

    // Inner supports.
    static VisualizorWindow3D *GetWindowPointer(const std::string &title, int32_t width, int32_t height, bool resizable, bool gpu);
    static void Shutdown();
    static void ReleaseGpuResources(VisualizorWindow3D &window);
    template <typename T>
    static void PreprocessImage(const T &image, uint8_t *buff);
    template <typename T>
    static void CreateTextureByImage(const T &image, GLuint &texture_id);
    static void ShowTextureInCurrentWindow(GLuint texture_id);
    static void UpdateFocusViewDepth();

private:
    // Basic parameters.
    static std::map<std::string, VisualizorWindow3D> windows_;
    // Parameters for operations and camera view.
    static CameraView camera_view_;
    static bool some_key_pressed_;
    static bool mouse_left_pressed_;
    static bool mouse_right_pressed_;
    static bool mouse_mid_pressed_;
    static float mouse_xpos_;
    static float mouse_ypos_;
    static Quat locked_camera_q_wc_;
    static Vec3 locked_camera_p_wc_;
    static float focus_view_depth_;
    // All storaged basic items.
    static std::vector<PointType> points_;
    static std::vector<LineType> lines_;
    static std::vector<DashedLineType> dashed_lines_;
    static std::vector<PoseType> poses_;
    static std::vector<EllipseType> ellipses_;
    static std::vector<CameraPoseType> camera_poses_;
    static std::vector<std::string> strings_;
    // All storaged advanced items.
    static std::vector<Gaussian3D> gaussians_3d_;
    static std::vector<Gaussian2D> guassians_2d_;
};

}  // namespace slam_visualizor

#endif  // end of _SLAM_UTILITY_3D_VISUALIZOR_H_
