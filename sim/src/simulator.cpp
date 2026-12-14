#include "armgs/sim/simulator.hpp"

#include "armgs/calibration_io.hpp"
#include "armgs/sim/base64.hpp"
#include "armgs/sim/viewer.hpp"

#include <mujoco/mujoco.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <thread>

namespace armgs::sim {
namespace {
namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;
constexpr double kPi = std::numbers::pi;

double steady_now() {
    return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
}
double epoch_now() {
    return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}
std::string utc_iso() {
    const std::time_t t = std::time(nullptr);
    std::tm tm{};
    gmtime_r(&t, &tm);
    char buf[32];
    std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%SZ", &tm);
    return buf;
}
std::string utc_stamp() {
    const std::time_t t = std::time(nullptr);
    std::tm tm{};
    gmtime_r(&t, &tm);
    char buf[24];
    std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", &tm);
    return buf;
}
std::string pad3(unsigned value) {
    std::ostringstream out;
    out << std::setw(3) << std::setfill('0') << value;
    return out.str();
}
void write_file(const fs::path &path, const void *data, std::size_t size) {
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    out.exceptions(std::ios::badbit | std::ios::failbit);
    out.write(static_cast<const char *>(data), static_cast<std::streamsize>(size));
}
void write_text_atomic(const fs::path &path, const std::string &text) {
    const fs::path tmp = path.string() + ".tmp";
    write_file(tmp, text.data(), text.size());
    fs::rename(tmp, path);
}
Eigen::Matrix4d gl_flip() {
    Eigen::Matrix4d f = Eigen::Matrix4d::Identity();
    f(1, 1) = -1;
    f(2, 2) = -1;
    return f;
}
nlohmann::json matrix4_rows(const Eigen::Matrix4d &m) {
    nlohmann::json rows = nlohmann::json::array();
    for (int r = 0; r < 4; ++r) {
        nlohmann::json row = nlohmann::json::array();
        for (int c = 0; c < 4; ++c) row.push_back(m(r, c));
        rows.push_back(std::move(row));
    }
    return rows;
}
nlohmann::json vec3_json(const Eigen::Vector3d &v) { return {v.x(), v.y(), v.z()}; }
nlohmann::json vec4_json(const Eigen::Vector4d &v) { return {v.x(), v.y(), v.z(), v.w()}; }
nlohmann::json joints_json(const Joints &q) {
    nlohmann::json out = nlohmann::json::array();
    for (int i = 0; i < 6; ++i) out.push_back(q[i]);
    return out;
}
nlohmann::json params_json(const OrbitParams &p) {
    return {{"center_m", vec3_json(p.center)},
            {"radius_m", p.radius},
            {"count", p.count},
            {"start_deg", p.start},
            {"sweep_deg", p.sweep},
            {"elevations_deg", p.elevations},
            {"roll_deg", p.roll}};
}
struct ViewRecord {
    unsigned index = 0;
    unsigned frame = 0;
    double azimuth = 0, elevation = 0;
    Eigen::Vector3d camera_xyz = Eigen::Vector3d::Zero();
    Eigen::Vector3d ee_xyz = Eigen::Vector3d::Zero();
    Eigen::Vector3d ee_rpy = Eigen::Vector3d::Zero();
    Joints joints = Joints::Zero();
    Eigen::Matrix4d camera_gl = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d camera_optical = Eigen::Matrix4d::Identity();
    double residual_m = 0, residual_rad = 0, aim_error_px = 0;
};

} // namespace

struct Simulator::Impl {
    SimOptions opt;
    mutable std::mutex mutex;
    std::unique_ptr<Viewer> viewer;
    mjModel *model = nullptr;
    mjData *data = nullptr;
    std::string model_dir;
    int ee_body = -1, cam_body = -1, cam_id = -1, mocap_id = -1;
    std::array<int, 6> joint_ids{}, act_ids{};
    hand_eye::CalibrationFile calib_file;
    hand_eye::Pose camera_to_ee = hand_eye::Pose::Identity();
    SceneConfig scene;
    OrbitParams params;
    Plan plan;
    uint64_t plan_version = 0;
    Joints home_q = Joints::Zero();
    Joints retract_q = Joints::Zero();
    Joints q_des = Joints::Zero();
    Joints q_cmd_from = Joints::Zero(), q_cmd_to = Joints::Zero();
    double seg_start = 0, seg_dur = 0;
    bool seg_active = false;
    bool homing_via_retract = false;
    double settle_start = 0;
    double paused_at = 0;
    double sim_started = 0, last_tick = 0, last_live_render = 0;
    double capture_total = 0;
    double fx = 409.36, fy = 409.36, cx = 424.0, cy = 265.0;
    double fovy_deg = 65.82;
    enum class Mode { Idle, Running, Paused, Done, Error, Homing };
    enum class Phase { None, Approach, Follow, Settle, Manual };
    Mode mode = Mode::Idle;
    Phase phase = Phase::None;
    std::size_t wp_index = 0;
    std::string stage = "等待操作", message, error;
    bool paused_flag_ = false;
    bool done_flag_ = false;
    std::string manual_done_stage = "手动摆位完成";
    fs::path dataset_path;
    std::string dataset_display;
    std::vector<ViewRecord> views;
    std::shared_ptr<const LiveFrame> live_frame;
    std::string transforms_cache, manifest_cache;
    unsigned live_seq = 0;

    explicit Impl(const SimOptions &options) : opt(options) {
        if (opt.width <= 0 || opt.height <= 0 || opt.fovy_deg <= 0) throw std::invalid_argument("invalid camera size");
        const fs::path model_abs = fs::absolute(opt.model_path);
        model_dir = model_abs.parent_path().string();
        if (!fs::exists(model_abs)) throw std::runtime_error("找不到 MuJoCo 场景文件: " + opt.model_path);
        if (!fs::exists(opt.scene_path)) throw std::runtime_error("找不到场景配置: " + opt.scene_path);
        if (!fs::exists(opt.handeye_path)) throw std::runtime_error("找不到手眼标定: " + opt.handeye_path);
        calib_file = hand_eye::load_calibration(opt.handeye_path);
        if (calib_file.calibration.mount != hand_eye::Mount::wrist)
            throw std::runtime_error("仿真仅支持腕部安装（wrist）的手眼标定");
        camera_to_ee = calib_file.calibration.camera_to_parent;

        {
            std::ifstream in(opt.scene_path);
            if (!in) throw std::runtime_error("无法读取场景配置: " + opt.scene_path);
            nlohmann::json j = nlohmann::json::parse(in);
            auto seed = j.at("seed_rad").get<std::vector<double>>();
            if (seed.size() != 6) throw std::runtime_error("scene seed_rad 需要 6 个元素");
            for (int i = 0; i < 6; ++i) scene.seed[i] = seed[i];
            scene.table_z = j.at("table_z_m").get<double>();
            scene.clearance = j.at("clearance_m").get<double>();
            auto radii = j.at("radii_m").get<std::vector<double>>();
            if (radii.size() != 5) throw std::runtime_error("scene radii_m 需要 5 个元素");
            for (int i = 0; i < 5; ++i) scene.radii[i] = radii[i];
            scene.object_radius = j.at("object_radius_m").get<double>();
            if (j.contains("spheres_m")) {
                for (const auto &s : j.at("spheres_m"))
                    scene.obstacles.emplace_back(s.at(0).get<double>(), s.at(1).get<double>(),
                                                 s.at(2).get<double>(), s.at(3).get<double>());
            }
        }

        // MuJoCo resolves mesh/texture paths against the working directory; load
        // the scene from its own directory so relative asset paths work from any
        // launch directory, then restore the process CWD.
        const fs::path old_cwd = fs::current_path();
        char err[4096] = {0};
        try {
            fs::current_path(model_dir);
            model = mj_loadXML(model_abs.filename().string().c_str(), nullptr, err, sizeof(err) - 1);
        } catch (...) {
            fs::current_path(old_cwd);
            throw;
        }
        fs::current_path(old_cwd);
        if (!model) throw std::runtime_error(std::string("MuJoCo 加载失败: ") + err);
        data = mj_makeData(model);
        if (!data) throw std::runtime_error("mj_makeData 失败");

        auto body_id = [&](const char *name) {
            const int id = mj_name2id(model, mjOBJ_BODY, name);
            if (id < 0) throw std::runtime_error(std::string("缺少 body: ") + name);
            return id;
        };
        ee_body = body_id("link6");
        cam_body = body_id("wrist_cam");
        cam_id = mj_name2id(model, mjOBJ_CAMERA, "wrist");
        if (cam_id < 0) throw std::runtime_error("缺少 wrist 相机");
        mocap_id = model->body_mocapid[cam_body];
        if (mocap_id < 0) throw std::runtime_error("wrist_cam 必须是 mocap body");
        for (int i = 0; i < 6; ++i) {
            const std::string jname = "joint" + std::to_string(i + 1);
            const std::string aname = "act_joint" + std::to_string(i + 1);
            joint_ids[i] = mj_name2id(model, mjOBJ_JOINT, jname.c_str());
            act_ids[i] = mj_name2id(model, mjOBJ_ACTUATOR, aname.c_str());
            if (joint_ids[i] < 0 || act_ids[i] < 0)
                throw std::runtime_error("MuJoCo 模型缺少关节或执行器: " + jname);
        }
        auto load_key = [&](const char *name, Joints &out) {
            const int key = mj_name2id(model, mjOBJ_KEY, name);
            if (key < 0) return false;
            for (int i = 0; i < 6; ++i) out[i] = model->key_qpos[key * model->nq + i];
            return true;
        };
        // 观察位与 scene.json 的 seed_rad 一致；收拢位用于末视角直接回观察位会碰撞时
        // 的两段回零。缺少 keyframe 时回退到同值，保证旧模型仍可运行。
        if (!load_key("home", home_q)) home_q << 0.9518, 1.1104, -0.5279, -0.7906, 1.1288, 1.8209;
        if (!load_key("retract", retract_q)) retract_q << 0.2, 1.1, -1.0, 0.3, 0.55, -0.2;

        // The wrist camera FOV defines the ideal pinhole intrinsics exported with
        // the dataset. cx/cy are the principal point at the image centre.
        fovy_deg = opt.fovy_deg;
        model->cam_fovy[cam_id] = static_cast<float>(fovy_deg);
        fx = fy = (opt.height / 2.0) / std::tan(fovy_deg * kPi / 360.0);
        cx = opt.width / 2.0;
        cy = opt.height / 2.0;

        viewer = std::make_unique<Viewer>(opt.width, opt.height);
        sim_started = steady_now();
        last_tick = sim_started;
        last_live_render = 0;

        mj_resetData(model, data);
        for (int i = 0; i < 6; ++i) data->qpos[model->jnt_qposadr[joint_ids[i]]] = home_q[i];
        data->qvel[0] = 0;
        q_des = home_q;
        mj_forward(model, data);
        drive_motors();

        params = OrbitParams{};
        if (opt.auto_plan) {
            plan = plan_orbit(params, camera_to_ee, scene);
            if (plan.valid) {
                plan_version = 1;
                q_des = plan.waypoints.front().joints;
                for (int i = 0; i < 6; ++i) data->qpos[model->jnt_qposadr[joint_ids[i]]] = q_des[i];
                data->qvel[0] = 0;
                mj_forward(model, data);
                drive_motors();
                stage = "等待操作";
                message = "默认轨迹可达：" + std::to_string(plan.views.size()) + " 个视角 / " +
                          std::to_string(plan.waypoints.size()) + " 个航点，可点击开始采集";
            } else {
                stage = "默认轨迹不可达";
                message = plan.error;
            }
        }
        update_camera_rig();
        // First live frame is rendered by the engine thread in tick(); EGL
        // contexts are per-thread and the engine thread may differ from the
        // constructing thread (server mode).
        last_live_render = 0;
    }

    ~Impl() {
        live_frame.reset();
        viewer.reset();
        if (data) mj_deleteData(data);
        if (model) mj_deleteModel(model);
    }

    Eigen::Isometry3d body_pose(int body) const {
        Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
        Eigen::Matrix3d r;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) r(i, j) = data->xmat[body * 9 + i * 3 + j];
        pose.linear() = r;
        pose.translation() = Eigen::Vector3d(data->xpos[body * 3], data->xpos[body * 3 + 1], data->xpos[body * 3 + 2]);
        return pose;
    }
    Eigen::Isometry3d ee_pose() const { return body_pose(ee_body); }
    Eigen::Isometry3d camera_optical_pose() const { return ee_pose() * camera_to_ee; }
    Joints actual_joints() const {
        Joints q;
        for (int i = 0; i < 6; ++i) q[i] = data->qpos[model->jnt_qposadr[joint_ids[i]]];
        return q;
    }
    Joints actual_velocity() const {
        Joints q;
        for (int i = 0; i < 6; ++i) q[i] = data->qvel[model->jnt_dofadr[joint_ids[i]]];
        return q;
    }

    void drive_motors() {
        // PD + gravity/Coriolis feed-forward on the joint motors.
        // Wrist joints have low inertia; rotor armature + damping in scene.xml
        // keep these gains stable at the 2 ms timestep.
        static const double kp[6] = {420.0, 720.0, 520.0, 120.0, 70.0, 40.0};
        static const double kd[6] = {38.0, 55.0, 40.0, 7.0, 4.5, 2.5};
        for (int i = 0; i < 6; ++i) {
            const int qadr = model->jnt_qposadr[joint_ids[i]];
            const int vadr = model->jnt_dofadr[joint_ids[i]];
            const int aid = act_ids[i];
            double tau = data->qfrc_bias[vadr] + kp[i] * (q_des[i] - data->qpos[qadr]) -
                         kd[i] * data->qvel[vadr];
            const double lo = model->actuator_ctrlrange[aid * 2];
            const double hi = model->actuator_ctrlrange[aid * 2 + 1];
            data->ctrl[aid] = std::clamp(tau, lo, hi);
        }
    }

    void step_physics(double elapsed) {
        const double dt = model->opt.timestep;
        int steps = static_cast<int>(std::llround(elapsed / dt));
        steps = std::clamp(steps, 1, 24);
        for (int k = 0; k < steps; ++k) {
            mj_forward(model, data);
            drive_motors();
            mj_step(model, data);
        }
        mj_forward(model, data);
    }

    void update_camera_rig() {
        const Eigen::Isometry3d optical = camera_optical_pose();
        const Eigen::Matrix4d gl = optical.matrix() * gl_flip();
        Eigen::Quaterniond q(gl.block<3, 3>(0, 0));
        q.normalize();
        for (int i = 0; i < 3; ++i) data->mocap_pos[mocap_id * 3 + i] = gl(i, 3);
        data->mocap_quat[mocap_id * 4 + 0] = q.w();
        data->mocap_quat[mocap_id * 4 + 1] = q.x();
        data->mocap_quat[mocap_id * 4 + 2] = q.y();
        data->mocap_quat[mocap_id * 4 + 3] = q.z();
        mj_forward(model, data);
    }

    void render_live() {
        update_camera_rig();
        auto frame = std::make_shared<LiveFrame>();
        viewer->render(model, data, "wrist", frame->rgb, frame->depth_m);
        frame->jpeg = encode_jpeg(frame->rgb.data(), opt.width, opt.height, 84);
        frame->seq = ++live_seq;
        frame->timestamp_s = epoch_now();
        frame->joints = actual_joints();
        frame->ee = ee_pose().matrix();
        frame->camera_optical = camera_optical_pose().matrix();
        frame->camera_gl = frame->camera_optical * gl_flip();
        live_frame = frame;
        last_live_render = steady_now();
    }

    SceneConfig collision_scene() const {
        SceneConfig local = scene;
        const Eigen::Vector3d center = plan.valid ? plan.params.center : params.center;
        local.obstacles.insert(local.obstacles.begin(),
                               Eigen::Vector4d(center.x(), center.y(), center.z(), scene.object_radius));
        return local;
    }

    std::string validate_joint_path(const Joints &from, const Joints &to) const {
        double delta = (to - from).cwiseAbs().maxCoeff();
        const int steps = std::max(1, static_cast<int>(std::ceil(delta / 0.01)));
        const SceneConfig local = collision_scene();
        try {
            for (int k = 0; k <= steps; ++k) {
                const Joints q = from + (to - from) * (static_cast<double>(k) / steps);
                check_collision(q, camera_to_ee, local);
            }
        } catch (const std::exception &e) {
            return e.what();
        }
        return {};
    }

    void start_segment(double now, const Joints &target, Phase new_phase, const std::string &label) {
        q_cmd_from = q_des;
        q_cmd_to = target;
        const double delta = (q_cmd_to - q_cmd_from).cwiseAbs().maxCoeff();
        double duration = new_phase == Phase::Approach ? std::max(0.75, delta / 1.5) : std::max(0.028, delta / 2.4);
        if (new_phase == Phase::Approach) duration = std::min(duration, 3.0);
        else duration = std::min(duration, 0.55);
        seg_start = now;
        seg_dur = duration;
        seg_active = true;
        phase = new_phase;
        stage = label;
    }

    void finish_capture() {
        mode = Mode::Done;
        phase = Phase::None;
        seg_active = false;
        done_flag_ = true;
        q_des = actual_joints();
        stage = "采集完成";
        message = "已保存 " + std::to_string(views.size()) + " 个视角 → " + dataset_display;
    }

    void advance_after_arrival(double now) {
        const auto &wp = plan.waypoints[wp_index];
        if (wp.capture) {
            phase = Phase::Settle;
            settle_start = now;
            stage = "等待停稳（视角 " + std::to_string(wp.capture_index) + "/" +
                    std::to_string(plan.views.size()) + "）";
            return;
        }
        ++wp_index;
        if (wp_index >= plan.waypoints.size()) {
            finish_capture();
            return;
        }
        start_segment(now, plan.waypoints[wp_index].joints, Phase::Follow,
                      "沿轨迹移动（视角 " + std::to_string(plan.views[std::min(wp_index, plan.views.size() - 1)].index) +
                          "/" + std::to_string(plan.views.size()) + "）");
    }

    nlohmann::json build_transforms() const {
        nlohmann::json frames = nlohmann::json::array();
        for (const auto &v : views) {
            frames.push_back({{"file_path", "images/" + pad3(v.frame) + ".png"},
                              {"transform_matrix", matrix4_rows(v.camera_gl)},
                              {"w", opt.width},
                              {"h", opt.height},
                              {"fl_x", fx},
                              {"fl_y", fy},
                              {"cx", cx},
                              {"cy", cy}});
        }
        return {{"camera_model", "OPENCV"}, {"frames", std::move(frames)}};
    }

    nlohmann::json build_manifest() const {
        nlohmann::json frames = nlohmann::json::array();
        for (const auto &v : views) {
            frames.push_back({{"index", v.index},
                              {"image", "images/" + pad3(v.frame) + ".png"},
                              {"depth", "depth/" + pad3(v.frame) + ".pgm"},
                              {"preview", "previews/" + pad3(v.frame) + ".jpg"},
                              {"azimuth_deg", v.azimuth},
                              {"elevation_deg", v.elevation},
                              {"camera_optical_xyz_m", vec3_json(v.camera_xyz)},
                              {"ee_xyz_m", vec3_json(v.ee_xyz)},
                              {"ee_rpy_rad", vec3_json(v.ee_rpy)},
                              {"joints_rad", joints_json(v.joints)},
                              {"residual_m", v.residual_m},
                              {"residual_rad", v.residual_rad},
                              {"aim_error_px", v.aim_error_px}});
        }
        return {{"schema", "armgs.sim.dataset/1"},
                {"created_utc", utc_iso()},
                {"tool", {{"name", "armgs"}, {"mode", "mujoco-sim"}, {"mujoco_version", mj_versionString()}}},
                {"robot", {{"model", "AgileX PiPER + AGX Gripper"},
                           {"source", "agilexrobotics/agx_arm_urdf (MIT)"},
                           {"ee_frame", "link6 (flange)"},
                           {"joint_names", {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"}}}},
                {"camera", {{"width", opt.width},
                            {"height", opt.height},
                            {"fx", fx},
                            {"fy", fy},
                            {"cx", cx},
                            {"cy", cy},
                            {"fovy_deg", fovy_deg},
                            {"model", "pinhole, ideal (no distortion)"}}},
                {"handeye", {{"schema", calib_file.calibration.mount == hand_eye::Mount::wrist ? "wrist" : "fixed"},
                             {"path", opt.handeye_path},
                             {"mount", "wrist"},
                             {"parent_frame", "ee"},
                             {"child_frame", "camera"},
                             {"matrix", matrix4_rows(camera_to_ee.matrix())}}},
                {"target", {{"center_m", vec3_json(plan.params.center)}, {"object_radius_m", scene.object_radius}}},
                {"orbit", params_json(plan.params)},
                {"frames", frames},
                {"conventions", {{"transform_matrix", "camera-to-base, OpenGL camera axes (+X right, +Y up, -Z forward)"},
                                 {"depth", "16-bit big-endian PGM, millimetres, 0 = invalid"},
                                 {"world", "base frame; table top at z = 0; metres"}}},
                {"notes", {"MuJoCo simulation ground-truth camera poses; residual values compare MuJoCo FK/pose against the planned C++ FK target."}}};
    }

    void publish_metadata() {
        transforms_cache = build_transforms().dump(2) + "\n";
        manifest_cache = build_manifest().dump(2) + "\n";
        write_text_atomic(dataset_path / "transforms.json", transforms_cache);
        write_text_atomic(dataset_path / "manifest.json", manifest_cache);
        std::ostringstream csv;
        csv << "index,image,depth,azimuth_deg,elevation_deg,ee_x_m,ee_y_m,ee_z_m,ee_rx_rad,ee_ry_rad,ee_rz_rad,"
               "camera_x_m,camera_y_m,camera_z_m,j1_rad,j2_rad,j3_rad,j4_rad,j5_rad,j6_rad,"
               "residual_m,residual_rad,aim_error_px\n";
        csv << std::setprecision(9);
        for (const auto &v : views) {
            csv << v.index << "," << "images/" << pad3(v.frame) << ".png," << "depth/" << pad3(v.frame) << ".pgm,"
                << v.azimuth << "," << v.elevation << ","
                << v.ee_xyz.x() << "," << v.ee_xyz.y() << "," << v.ee_xyz.z() << ","
                << v.ee_rpy.x() << "," << v.ee_rpy.y() << "," << v.ee_rpy.z() << ","
                << v.camera_xyz.x() << "," << v.camera_xyz.y() << "," << v.camera_xyz.z();
            for (int i = 0; i < 6; ++i) csv << "," << v.joints[i];
            csv << "," << v.residual_m << "," << v.residual_rad << "," << v.aim_error_px << "\n";
        }
        write_text_atomic(dataset_path / "poses.csv", csv.str());
    }

    void capture_current() {
        update_camera_rig();
        auto frame = std::make_shared<LiveFrame>();
        viewer->render(model, data, "wrist", frame->rgb, frame->depth_m);
        frame->jpeg = encode_jpeg(frame->rgb.data(), opt.width, opt.height, 88);
        frame->seq = ++live_seq;
        frame->timestamp_s = epoch_now();
        frame->joints = actual_joints();
        frame->ee = ee_pose().matrix();
        frame->camera_optical = camera_optical_pose().matrix();
        frame->camera_gl = frame->camera_optical * gl_flip();
        live_frame = frame;
        last_live_render = steady_now();

        const auto &wp = plan.waypoints[wp_index];
        const auto &view = plan.views[wp.capture_index - 1];
        const Eigen::Isometry3d target_ee = forward(wp.joints);
        const Eigen::Isometry3d actual_ee = ee_pose();
        const double residual_m = (target_ee.translation() - actual_ee.translation()).norm();
        const double residual_rad =
            Eigen::AngleAxisd(target_ee.linear().transpose() * actual_ee.linear()).angle();

        const Eigen::Isometry3d optical = camera_optical_pose();
        const Eigen::Vector3d p = optical.inverse() * plan.params.center;
        double aim_error_px = 9999.0;
        if (p.z() > 1e-6) {
            const double u = cx + fx * p.x() / p.z();
            const double v = cy + fy * p.y() / p.z();
            aim_error_px = std::hypot(u - cx, v - cy);
        }

        ViewRecord record;
        record.index = static_cast<unsigned>(views.size() + 1);
        record.frame = static_cast<unsigned>(views.size());
        record.azimuth = view.azimuth_deg;
        record.elevation = view.elevation_deg;
        record.camera_xyz = optical.translation();
        record.ee_xyz = actual_ee.translation();
        record.ee_rpy = rpy_from_matrix(actual_ee.linear());
        record.joints = actual_joints();
        record.camera_gl = optical.matrix() * gl_flip();
        record.camera_optical = optical.matrix();
        record.residual_m = residual_m;
        record.residual_rad = residual_rad;
        record.aim_error_px = aim_error_px;

        const std::string stem = pad3(record.frame);
        const auto png = encode_png(frame->rgb.data(), opt.width, opt.height);
        write_file(dataset_path / "images" / (stem + ".png"), png.data(), png.size());
        const auto depth_pgm = encode_depth_pgm(frame->depth_m.data(), opt.width, opt.height);
        write_file(dataset_path / "depth" / (stem + ".pgm"), depth_pgm.data(), depth_pgm.size());
        write_file(dataset_path / "previews" / (stem + ".jpg"), frame->jpeg.data(), frame->jpeg.size());

        views.push_back(record);
        publish_metadata();

        nlohmann::json view_json = {
            {"index", record.index},
            {"image", "images/" + stem + ".png"},
            {"depth", "depth/" + stem + ".pgm"},
            {"azimuth_deg", record.azimuth},
            {"elevation_deg", record.elevation},
            {"camera_gl_matrix", matrix4_rows(record.camera_gl)},
            {"camera_optical_matrix", matrix4_rows(record.camera_optical)},
            {"ee_matrix", matrix4_rows(actual_ee.matrix())},
            {"joints_rad", joints_json(record.joints)},
            {"planned_joints_rad", joints_json(wp.joints)},
            {"q_des_rad", joints_json(q_des)},
            {"settle_seconds", steady_now() - settle_start},
            {"target_ee_xyz_m", vec3_json(target_ee.translation())},
            {"actual_ee_xyz_m", vec3_json(actual_ee.translation())},
            {"residual_m", record.residual_m},
            {"residual_rad", record.residual_rad},
            {"aim_error_px", record.aim_error_px}};
        write_text_atomic(dataset_path / "views" / (stem + ".json"), view_json.dump(2) + "\n");
        stage = "已保存视角 " + std::to_string(record.index) + "/" + std::to_string(plan.views.size());
    }

    fs::path create_dataset_dir() {
        fs::create_directories(opt.datasets_dir);
        const std::string base = "sim_" + utc_stamp();
        fs::path candidate = fs::path(opt.datasets_dir) / base;
        for (int suffix = 2; fs::exists(candidate); ++suffix) {
            candidate = fs::path(opt.datasets_dir) / (base + "_" + std::to_string(suffix));
        }
        fs::create_directories(candidate / "images");
        fs::create_directories(candidate / "depth");
        fs::create_directories(candidate / "previews");
        fs::create_directories(candidate / "views");
        dataset_path = candidate;
        dataset_display = candidate.lexically_normal().generic_string();
        return candidate;
    }

    void tick_impl() {
        const double now = steady_now();
        double elapsed = now - last_tick;
        last_tick = now;
        if (elapsed < 0) elapsed = 0;
        if (elapsed > 0.08) elapsed = 0.08;

        if (mode == Mode::Running) {
            if (phase == Phase::Approach || phase == Phase::Follow) {
                const double u = std::clamp((now - seg_start) / std::max(seg_dur, 1e-6), 0.0, 1.0);
                const double s = u * u * (3.0 - 2.0 * u);
                q_des = q_cmd_from + s * (q_cmd_to - q_cmd_from);
                if (u >= 1.0) {
                    q_des = q_cmd_to;
                    seg_active = false;
                    advance_after_arrival(now);
                }
            }
        } else if (mode == Mode::Homing && seg_active) {
            const double u = std::clamp((now - seg_start) / std::max(seg_dur, 1e-6), 0.0, 1.0);
            const double s = u * u * (3.0 - 2.0 * u);
            q_des = q_cmd_from + s * (q_cmd_to - q_cmd_from);
            if (u >= 1.0) {
                q_des = q_cmd_to;
                seg_active = false;
                phase = Phase::None;
                if (mode == Mode::Homing && homing_via_retract) {
                    // 先到收拢位，再进入观察位；两段都属于一次回零。
                    homing_via_retract = false;
                    start_segment(now, home_q, Phase::Manual, "回零中：观察位");
                    message = "回零中：进入观察位";
                } else {
                    mode = Mode::Idle;
                    stage = manual_done_stage;
                    message = manual_done_stage;
                }
            }
        }

        step_physics(elapsed);
        update_camera_rig();

        if (mode == Mode::Running && phase == Phase::Settle) {
            const double settle_elapsed = now - settle_start;
            const Joints q = actual_joints();
            const Joints v = actual_velocity();
            double qerr = 0, vmax = 0;
            for (int i = 0; i < 6; ++i) {
                qerr = std::max(qerr, std::abs(q[i] - q_des[i]));
                vmax = std::max(vmax, std::abs(v[i]));
            }
            const bool settled = settle_elapsed >= 0.16 && qerr < 0.006 && vmax < 0.06;
            if (settled || settle_elapsed >= 1.2) {
                capture_current();
                ++wp_index;
                if (wp_index >= plan.waypoints.size()) {
                    finish_capture();
                } else {
                    start_segment(steady_now(), plan.waypoints[wp_index].joints, Phase::Follow,
                                  "移动到视角 " +
                                      std::to_string(plan.views[std::min<std::size_t>(
                                          wp_index, plan.views.size() - 1)].index) +
                                      "/" + std::to_string(plan.views.size()));
                }
            }
        }

        if (mode != Mode::Running || phase != Phase::Settle) {
            const double interval = 1.0 / std::max(1.0, opt.live_fps);
            if (steady_now() - last_live_render >= interval) render_live();
        }
    }

    std::string plan_error_object() const { return plan.error; }

    nlohmann::json state_json() const {
        const Eigen::Isometry3d ee = ee_pose();
        const Eigen::Isometry3d optical = camera_optical_pose();
        const Joints q = actual_joints();
        const auto rpy = rpy_from_matrix(ee.linear());
        const auto cam_rpy = rpy_from_matrix(optical.linear());
        const auto quat = quat_xyzw_from_matrix(optical.linear());

        nlohmann::json plan_views = nlohmann::json::array();
        for (const auto &v : plan.views) {
            plan_views.push_back({{"index", v.index},
                                  {"azimuth_deg", v.azimuth_deg},
                                  {"elevation_deg", v.elevation_deg},
                                  {"camera_xyz_m", vec3_json(v.camera_xyz)},
                                  {"ee_xyz_m", vec3_json(v.ee_xyz)},
                                  {"joints_rad", joints_json(v.joints)}});
        }
        nlohmann::json capture_views = nlohmann::json::array();
        for (const auto &v : views) {
            capture_views.push_back({{"index", v.index},
                                     {"file", "images/" + pad3(v.frame) + ".png"},
                                     {"preview_url", "/api/views/" + std::to_string(v.index) + ".jpg"},
                                     {"azimuth_deg", v.azimuth},
                                     {"elevation_deg", v.elevation},
                                     {"camera_xyz_m", vec3_json(v.camera_xyz)},
                                     {"residual_m", v.residual_m},
                                     {"residual_rad", v.residual_rad},
                                     {"aim_error_px", v.aim_error_px}});
        }

        const char *mode_name = "idle";
        switch (mode) {
            case Mode::Idle: mode_name = "idle"; break;
            case Mode::Running: mode_name = "running"; break;
            case Mode::Paused: mode_name = "paused"; break;
            case Mode::Done: mode_name = "done"; break;
            case Mode::Error: mode_name = "error"; break;
            case Mode::Homing: mode_name = "homing"; break;
        }
        const bool active = mode == Mode::Running || mode == Mode::Paused;
        const unsigned waypoints = static_cast<unsigned>(plan.waypoints.size());
        unsigned waypoint_progress = 0;
        if (active) waypoint_progress = static_cast<unsigned>(std::min<std::size_t>(wp_index, waypoints));
        else if (mode == Mode::Done) waypoint_progress = waypoints;

        const auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                std::chrono::system_clock::now().time_since_epoch())
                                .count();
        const auto &lim = [&]() {
            static const std::array<std::array<double, 2>, 6> limits = {{
                {-2.618, 2.168}, {0.0, 3.14}, {-2.967, 0.0},
                {-1.745, 1.745}, {-1.22, 1.22}, {-2.0944, 2.0944}}};
            return limits;
        }();

        nlohmann::json limits = nlohmann::json::array();
        for (const auto &l : lim) limits.push_back({l[0], l[1]});

        nlohmann::json robot = {
            {"model", "AgileX PiPER + AGX Gripper"},
            {"joint_names", {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"}},
            {"joints_rad", joints_json(q)},
            {"joint_targets_rad", joints_json(q_des)},
            {"joint_limits_rad", limits},
            {"ee", {{"xyz_m", vec3_json(ee.translation())}, {"rpy_rad", vec3_json(rpy)}}},
            {"camera", {{"xyz_m", vec3_json(optical.translation())},
                        {"quat_xyzw", vec4_json(quat)},
                        {"rpy_rad", vec3_json(cam_rpy)}}}};

        nlohmann::json plan_json = {
            {"valid", plan.valid},
            {"params", params_json(plan.valid ? plan.params : params)},
            {"views", plan_views},
            {"waypoint_count", waypoints},
            {"capture_count", static_cast<unsigned>(plan.views.size())},
            {"reachable", plan.valid},
            {"error", plan.error}};

        nlohmann::json capture_json = {
            {"active", active},
            {"paused", mode == Mode::Paused},
            {"done", done_flag_},
            {"dataset_dir", dataset_display},
            {"captured", static_cast<unsigned>(views.size())},
            {"total", static_cast<unsigned>(capture_total)},
            {"views", capture_views}};

        return {{"server_time_ms", now_ms},
                {"sim", {{"mode", mode_name},
                         {"stage", stage},
                         {"message", message},
                         {"error", error},
                         {"progress", {{"waypoint", waypoint_progress},
                                       {"waypoints", waypoints},
                                       {"capture", static_cast<unsigned>(views.size())},
                                       {"captures", static_cast<unsigned>(plan.views.size())}}},
                         {"sim_time_s", steady_now() - sim_started}}},
                {"robot", robot},
                {"calibration", {{"path", opt.handeye_path},
                                 {"mount", "wrist"},
                                 {"matrix", matrix4_rows(camera_to_ee.matrix())}}},
                {"camera", {{"width", opt.width},
                            {"height", opt.height},
                            {"fx", fx},
                            {"fy", fy},
                            {"cx", cx},
                            {"cy", cy},
                            {"fovy_deg", fovy_deg},
                            {"url", "/api/camera.jpg"}}},
                {"target", {{"center_m", vec3_json(plan.valid ? plan.params.center : params.center)},
                            {"object_radius_m", scene.object_radius}}},
                {"plan", plan_json},
                {"capture", capture_json}};
    }

    nlohmann::json plan_points_json() const {
        struct P {
            float x, y, z, r, g, b, a;
        };
        std::vector<P> pts;
        if (plan.valid) {
            for (std::size_t i = 0; i < plan.waypoints.size() && i < plan.camera_points.size(); ++i) {
                const bool cap = plan.waypoints[i].capture;
                const auto &p = plan.camera_points[i];
                pts.push_back({static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z()),
                               cap ? 0.35f : 1.0f, cap ? 0.95f : 0.72f, cap ? 0.62f : 0.25f, 1.0f});
            }
        }
        std::vector<unsigned char> bytes(pts.size() * 16);
        for (std::size_t i = 0; i < pts.size(); ++i) {
            unsigned char *p = bytes.data() + i * 16;
            std::memcpy(p, &pts[i].x, 12);
            p[12] = static_cast<unsigned char>(std::lround(pts[i].r * 255));
            p[13] = static_cast<unsigned char>(std::lround(pts[i].g * 255));
            p[14] = static_cast<unsigned char>(std::lround(pts[i].b * 255));
            p[15] = 255;
        }
        const int FLOAT32 = 7, UINT8 = 1;
        return {{"frame_id", "base"},
                {"pose", {{"position", {{"x", 0}, {"y", 0}, {"z", 0}}},
                          {"orientation", {{"x", 0}, {"y", 0}, {"z", 0}, {"w", 1}}}}},
                {"point_stride", 16},
                {"fields", {{{"name", "x"}, {"offset", 0}, {"type", FLOAT32}},
                            {{"name", "y"}, {"offset", 4}, {"type", FLOAT32}},
                            {{"name", "z"}, {"offset", 8}, {"type", FLOAT32}},
                            {{"name", "red"}, {"offset", 12}, {"type", UINT8}},
                            {{"name", "green"}, {"offset", 13}, {"type", UINT8}},
                            {{"name", "blue"}, {"offset", 14}, {"type", UINT8}},
                            {{"name", "alpha"}, {"offset", 15}, {"type", UINT8}}}},
                {"data", base64_encode(bytes.data(), bytes.size())}};
    }
};

Simulator::Simulator(const SimOptions &options) : impl_(std::make_unique<Impl>(options)) {}
Simulator::~Simulator() = default;

void Simulator::tick() {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    try {
        impl_->tick_impl();
    } catch (const std::exception &e) {
        impl_->mode = Impl::Mode::Error;
        impl_->phase = Impl::Phase::None;
        impl_->seg_active = false;
        impl_->done_flag_ = false;
        impl_->error = e.what();
        impl_->stage = "仿真错误";
        impl_->message = std::string("仿真异常：") + e.what();
    }
}

nlohmann::json Simulator::state_json() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->state_json();
}
nlohmann::json Simulator::plan_points_json() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->plan_points_json();
}
uint64_t Simulator::plan_version() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->plan_version;
}
std::shared_ptr<const LiveFrame> Simulator::live() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->live_frame;
}
nlohmann::json Simulator::intrinsics_json() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return {{"width", impl_->opt.width}, {"height", impl_->opt.height},
            {"distortion_model", "plumb_bob"}, {"D", {0, 0, 0, 0, 0}},
            {"K", {impl_->fx, 0, impl_->cx, 0, impl_->fy, impl_->cy, 0, 0, 1}},
            {"R", {1, 0, 0, 0, 1, 0, 0, 0, 1}},
            {"P", {impl_->fx, 0, impl_->cx, 0, 0, impl_->fy, impl_->cy, 0, 0, 0, 1, 0}}};
}
std::string Simulator::transforms_json() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->transforms_cache;
}
bool Simulator::view_jpeg(unsigned index, std::vector<unsigned char> &out) const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (index < 1 || index > impl_->views.size()) return false;
    const auto path = impl_->dataset_path / "previews" / (pad3(impl_->views[index - 1].frame) + ".jpg");
    std::ifstream in(path, std::ios::binary);
    if (!in) return false;
    out.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    return !out.empty();
}
const std::string &Simulator::dataset_dir() const { return impl_->dataset_display; }
const SimOptions &Simulator::options() const { return impl_->opt; }

std::string Simulator::set_plan(const OrbitParams &params) {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (impl_->mode == Impl::Mode::Running || impl_->mode == Impl::Mode::Paused || impl_->mode == Impl::Mode::Homing)
        return "当前正在运动或采集，无法重新规划";
    impl_->params = params;
    impl_->plan = plan_orbit(params, impl_->camera_to_ee, impl_->scene);
    ++impl_->plan_version;
    impl_->views.clear();
    impl_->capture_total = 0;
    impl_->done_flag_ = false;
    impl_->dataset_path.clear();
    impl_->dataset_display.clear();
    impl_->transforms_cache.clear();
    impl_->manifest_cache.clear();
    impl_->mode = Impl::Mode::Idle;
    impl_->phase = Impl::Phase::None;
    impl_->seg_active = false;
    impl_->error.clear();
    if (!impl_->plan.valid) {
        impl_->stage = "规划失败";
        impl_->message = impl_->plan.error;
        return impl_->plan.error;
    }
    impl_->stage = "等待操作";
    impl_->message = "轨迹可达：" + std::to_string(impl_->plan.views.size()) + " 个视角 / " +
                     std::to_string(impl_->plan.waypoints.size()) + " 个航点";
    return {};
}

std::string Simulator::start() {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (impl_->mode == Impl::Mode::Running || impl_->mode == Impl::Mode::Paused)
        return "采集已在运行，请使用暂停或停止";
    if (impl_->mode == Impl::Mode::Homing) return "机械臂正在运动，请稍候";
    if (!impl_->plan.valid) {
        impl_->plan = plan_orbit(impl_->params, impl_->camera_to_ee, impl_->scene);
        ++impl_->plan_version;
        if (!impl_->plan.valid) {
            impl_->mode = Impl::Mode::Error;
            impl_->stage = "无法开始采集";
            impl_->error = impl_->plan.error;
            impl_->message = "无法开始采集：" + impl_->plan.error;
            return impl_->error;
        }
    }
    if (impl_->plan.waypoints.empty()) return "轨迹为空";
    const Joints from = impl_->actual_joints();
    const std::string bad = impl_->validate_joint_path(from, impl_->plan.waypoints.front().joints);
    if (!bad.empty()) {
        // If the arm is not at the default pose, try approaching through home first.
        const std::string home_bad = impl_->validate_joint_path(impl_->home_q, impl_->plan.waypoints.front().joints);
        impl_->mode = Impl::Mode::Error;
        impl_->error = "当前位姿到首个视角的关节路径会碰撞（" + bad + "）" +
                       (home_bad.empty() ? "；请先回零再开始" : "；回零路径也不可达，请复位");
        impl_->stage = "无法开始采集";
        impl_->message = impl_->error;
        return impl_->error;
    }
    impl_->views.clear();
    impl_->capture_total = static_cast<double>(impl_->plan.views.size());
    impl_->create_dataset_dir();
    impl_->transforms_cache.clear();
    impl_->manifest_cache.clear();
    impl_->done_flag_ = false;
    impl_->error.clear();
    impl_->mode = Impl::Mode::Running;
    impl_->wp_index = 0;
    impl_->q_des = from;
    impl_->start_segment(steady_now(), impl_->plan.waypoints.front().joints, Impl::Phase::Approach,
                         "移动到首个视角");
    impl_->message = "开始自动采集：" + std::to_string(impl_->plan.views.size()) + " 个视角";
    return {};
}

void Simulator::pause() {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (impl_->mode != Impl::Mode::Running) return;
    impl_->mode = Impl::Mode::Paused;
    impl_->paused_at = steady_now();
    impl_->stage = "已暂停";
    impl_->message = "采集已暂停，可继续或停止";
}

void Simulator::resume() {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (impl_->mode != Impl::Mode::Paused) return;
    const double now = steady_now();
    const double shift = now - impl_->paused_at;
    impl_->seg_start += shift;
    impl_->settle_start += shift;
    impl_->mode = Impl::Mode::Running;
    impl_->stage = "继续采集";
    impl_->message = "继续采集";
}

void Simulator::stop() {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (impl_->mode != Impl::Mode::Running && impl_->mode != Impl::Mode::Paused) return;
    impl_->mode = Impl::Mode::Idle;
    impl_->phase = Impl::Phase::None;
    impl_->seg_active = false;
    impl_->done_flag_ = false;
    impl_->q_des = impl_->actual_joints();
    impl_->error.clear();
    impl_->stage = "已停止";
    impl_->message = "已停止采集，已保存 " + std::to_string(impl_->views.size()) + " 个视角（数据集保留）";
}

std::string Simulator::home() {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (impl_->mode == Impl::Mode::Running || impl_->mode == Impl::Mode::Paused)
        return "请先停止采集再回零";
    if (impl_->mode == Impl::Mode::Homing) return "机械臂正在运动，请稍候";
    const Joints from = impl_->actual_joints();
    impl_->mode = Impl::Mode::Homing;
    impl_->manual_done_stage = "已回零（观察位）";
    impl_->q_des = from;
    impl_->error.clear();
    const std::string direct = impl_->validate_joint_path(from, impl_->home_q);
    if (direct.empty()) {
        impl_->homing_via_retract = false;
        impl_->start_segment(steady_now(), impl_->home_q, Impl::Phase::Manual, "回零中：观察位");
        impl_->message = "回零中";
        return {};
    }
    // 末视角通常不能直接跨到观察位（路径会穿过目标物体）；先收拢再进观察位。
    const std::string to_retract = impl_->validate_joint_path(from, impl_->retract_q);
    const std::string retract_to_home = impl_->validate_joint_path(impl_->retract_q, impl_->home_q);
    if (to_retract.empty() && retract_to_home.empty()) {
        impl_->homing_via_retract = true;
        impl_->start_segment(steady_now(), impl_->retract_q, Impl::Phase::Manual, "回零中：先收拢");
        impl_->message = "回零中（先收拢再回观察位）";
        return {};
    }
    impl_->mode = Impl::Mode::Idle;
    impl_->stage = "无法回零";
    impl_->error = "回零路径碰撞：直连 " + direct + "；经收拢位 " +
                   (!to_retract.empty() ? to_retract : retract_to_home);
    impl_->message = impl_->error;
    return impl_->error;
}

std::string Simulator::jog(const Joints &joints) {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (impl_->mode != Impl::Mode::Idle) return "仅空闲状态可手动摆位";
    if (!joints.allFinite()) return "关节角无效";
    static const double lo[6] = {-2.618, 0.0, -2.967, -1.745, -1.22, -2.0944};
    static const double hi[6] = {2.168, 3.14, 0.0, 1.745, 1.22, 2.0944};
    for (int i = 0; i < 6; ++i)
        if (joints[i] < lo[i] || joints[i] > hi[i]) return "关节角超出 PiPER 限位";
    const Joints from = impl_->actual_joints();
    const std::string bad = impl_->validate_joint_path(from, joints);
    if (!bad.empty()) return "手动摆位路径碰撞：" + bad;
    impl_->mode = Impl::Mode::Homing;
    impl_->homing_via_retract = false;
    impl_->manual_done_stage = "手动摆位完成";
    impl_->q_des = from;
    impl_->start_segment(steady_now(), joints, Impl::Phase::Manual, "手动摆位中");
    impl_->message = "移动到手动关节角";
    impl_->error.clear();
    return {};
}

void Simulator::reset() {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->mode = Impl::Mode::Idle;
    impl_->phase = Impl::Phase::None;
    impl_->seg_active = false;
    impl_->homing_via_retract = false;
    impl_->done_flag_ = false;
    impl_->plan = Plan{};
    impl_->params = OrbitParams{};
    ++impl_->plan_version;
    impl_->views.clear();
    impl_->capture_total = 0;
    impl_->dataset_path.clear();
    impl_->dataset_display.clear();
    impl_->transforms_cache.clear();
    impl_->manifest_cache.clear();
    impl_->error.clear();
    mj_resetData(impl_->model, impl_->data);
    for (int i = 0; i < 6; ++i)
        impl_->data->qpos[impl_->model->jnt_qposadr[impl_->joint_ids[i]]] = impl_->home_q[i];
    impl_->q_des = impl_->home_q;
    mj_forward(impl_->model, impl_->data);
    impl_->drive_motors();
    impl_->update_camera_rig();
    impl_->last_live_render = 0;
    impl_->stage = "已复位";
    impl_->message = "仿真与规划已复位，可重新规划或开始采集";
}

} // namespace armgs::sim
