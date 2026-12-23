/**
 * @file base_link_cloud_filter_node.cpp
 * @brief 山猫 M20 Pro base_link 点云自遮挡裁剪与帧名规范化节点（零外参/零 TF 变换）。
 *
 * M20 Pro base_link self-occlusion crop filter & frame normalizer.
 *
 * 设计依据 (对应 §3.1 & A0-1 / A0-4 / E-31):
 *   1. 山猫 M20 Pro 出厂默认 send_separately=false 时，/LIDAR/POINTS (10 Hz) 已由原厂
 *      rsdriver 在驱动层完成前后双 96 线雷达拼接并变换至 base_link 坐标系，仅 header 的
 *      frame_id 仍写为 lidar_link。
 *   2. 本节点**严格不做任何 TF 查询或坐标变换**，直接将输入点视为 base_link 坐标：
 *      - 过滤非有限点 (NaN/Inf) 与超出 [min_range, max_range] 的点；
 *      - 剔除 M20 机身/轮腿自遮挡包围盒内的点（定义在 base_link，默认不误裁台阶立面）；
 *      - 原样拷贝保留每个点的完整二进制记录（point_step 字节），100% 无损保留
 *        intensity / ring / timestamp 等全部字段（同时兼容 XYZIRT 与 XYZI）；
 *      - 将输出 header.frame_id 规范化为 target_frame ("base_link")，供 SCAN-Planner
 *        (cloud_is_world=false, need_extrinsic=false) 与 RViz2 (通过 world->base_link TF)
 *        直接使用，避免为 lidar_link 伪造 TF。
 */

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <std_msgs/msg/string.hpp>

namespace scan_planner
{

class BaseLinkCloudFilterNode : public rclcpp::Node
{
public:
  BaseLinkCloudFilterNode() : Node("base_link_cloud_filter")
  {
    input_topic_ = declare_parameter<std::string>("input_topic", "/LIDAR/POINTS");
    output_topic_ = declare_parameter<std::string>("output_topic", "/m20/lidar/points_filtered");
    target_frame_ = declare_parameter<std::string>("target_frame", "base_link");

    input_qos_best_effort_ = declare_parameter<bool>("input_qos_best_effort", true);
    output_qos_reliable_ = declare_parameter<bool>("output_qos_reliable", true);
    restamp_to_now_ = declare_parameter<bool>("restamp_to_now", false);

    min_range_ = declare_parameter<double>("min_range", 0.22);
    max_range_ = declare_parameter<double>("max_range", 30.0);
    z_min_ = declare_parameter<double>("z_min", -1.6);
    z_max_ = declare_parameter<double>("z_max", 1.6);
    voxel_leaf_size_ = declare_parameter<double>("voxel_leaf_size", 0.05);
    far_ray_clamp_range_ = declare_parameter<double>("far_ray_clamp_range", 5.3);
    far_voxel_leaf_size_ = declare_parameter<double>("far_voxel_leaf_size", 0.15);
    pub_queue_depth_ = std::max(1, static_cast<int>(declare_parameter<int>("pub_queue_depth", 2)));
    enable_self_filter_ = declare_parameter<bool>("enable_self_filter", true);
    self_filter_min_ = declare_parameter<std::vector<double>>(
        "self_filter_min", {-0.66, -0.50, -0.38});
    self_filter_max_ = declare_parameter<std::vector<double>>(
        "self_filter_max", {0.66, 0.50, 0.55});

    // 烟雾点云滤除参数 (LIOR 反射强度 + 3D 体素空间密度 + 多帧时间持续性)：
    // - standard (默认开启): 滤除火源低反射率/稀疏/飘动烟雾，同时完整保留墙体、门框、灭火盆与行人；
    // - heavy (浓烟强力穿烟): 针对浓烟场景提高强度/密度/帧持久化门槛，穿透浓烟不误停；
    // - off: 关闭烟雾滤除。
    smoke_filter_mode_ = declare_parameter<std::string>("smoke_filter_mode", "standard");
    smoke_density_voxel_ = declare_parameter<double>("smoke_density_voxel", 0.12);
    smoke_near_range_ = declare_parameter<double>("smoke_near_range", 3.0);
    smoke_intensity_hard_drop_ = declare_parameter<double>("smoke_intensity_hard_drop", 8.0);
    smoke_intensity_soft_max_ = declare_parameter<double>("smoke_intensity_soft_max", 18.0);
    smoke_min_pts_near_ = declare_parameter<int>("smoke_min_pts_near", 6);
    smoke_min_pts_far_ = declare_parameter<int>("smoke_min_pts_far", 3);
    smoke_min_persist_frames_ = declare_parameter<int>("smoke_min_persist_frames", 2);
    applySmokeModePreset(smoke_filter_mode_, /*log=*/false);

    seen_voxels_.reserve(16384);
    prev_persist_cells_.reserve(4096);
    curr_persist_cells_.reserve(4096);

    rclcpp::QoS pub_qos(static_cast<std::size_t>(pub_queue_depth_));
    if (output_qos_reliable_)
    {
      pub_qos.reliable();
    }
    else
    {
      pub_qos.best_effort();
    }
    pub_qos.durability_volatile();
    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic_, pub_qos);

    rclcpp::QoS sub_qos = input_qos_best_effort_
                              ? rclcpp::SensorDataQoS()
                              : rclcpp::QoS(static_cast<std::size_t>(pub_queue_depth_)).reliable();
    sub_qos.keep_last(1);
    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        input_topic_, sub_qos,
        std::bind(&BaseLinkCloudFilterNode::cloudCallback, this, std::placeholders::_1));

    rclcpp::QoS mode_qos(1);
    mode_qos.reliable();
    mode_qos.transient_local();
    smoke_mode_sub_ = create_subscription<std_msgs::msg::String>(
        "/m20/smoke_filter_mode", mode_qos,
        [this](const std_msgs::msg::String::ConstSharedPtr m) {
          if (m)
          {
            applySmokeModePreset(m->data, /*log=*/true);
          }
        });

    RCLCPP_INFO(
        get_logger(),
        "BaseLinkCloudFilter ready (NO TF/extrinsic applied): '%s' -> '%s' (frame='%s', "
        "self_filter=%s, range=[%.2f, %.1f]m, z=[%.2f, %.2f]m, voxel=%.3fm, far_clamp=%.2fm/%.2fm, "
        "smoke_mode=%s [hard<%.1f, soft<%.1f, min_pts=%d/%d, persist>=%d], q=%d, restamp=%s)",
        input_topic_.c_str(), output_topic_.c_str(), target_frame_.c_str(),
        enable_self_filter_ ? "true" : "false", min_range_, max_range_,
        z_min_, z_max_, voxel_leaf_size_, far_ray_clamp_range_, far_voxel_leaf_size_,
        smoke_filter_mode_.c_str(), smoke_intensity_hard_drop_, smoke_intensity_soft_max_,
        smoke_min_pts_near_, smoke_min_pts_far_, smoke_min_persist_frames_,
        pub_queue_depth_, restamp_to_now_ ? "true" : "false");
  }

private:
  static const sensor_msgs::msg::PointField *findField(
      const sensor_msgs::msg::PointCloud2 &msg, const std::string &name)
  {
    for (const auto &f : msg.fields)
    {
      if (f.name == name)
      {
        return &f;
      }
    }
    return nullptr;
  }

  static double readFloatField(
      const std::uint8_t *base_ptr, const sensor_msgs::msg::PointField &field,
      std::uint32_t point_step)
  {
    const std::uint8_t *ptr = base_ptr + field.offset;
    if (field.datatype == sensor_msgs::msg::PointField::FLOAT32 &&
        field.offset + sizeof(float) <= point_step)
    {
      float v = 0.0f;
      std::memcpy(&v, ptr, sizeof(float));
      return static_cast<double>(v);
    }
    if (field.datatype == sensor_msgs::msg::PointField::FLOAT64 &&
        field.offset + sizeof(double) <= point_step)
    {
      double v = 0.0;
      std::memcpy(&v, ptr, sizeof(double));
      return v;
    }
    return std::numeric_limits<double>::quiet_NaN();
  }

  static void writeFloatField(
      std::uint8_t *base_ptr, const sensor_msgs::msg::PointField &field,
      std::uint32_t point_step, double value)
  {
    std::uint8_t *ptr = base_ptr + field.offset;
    if (field.datatype == sensor_msgs::msg::PointField::FLOAT32 &&
        field.offset + sizeof(float) <= point_step)
    {
      const float v = static_cast<float>(value);
      std::memcpy(ptr, &v, sizeof(float));
    }
    else if (field.datatype == sensor_msgs::msg::PointField::FLOAT64 &&
             field.offset + sizeof(double) <= point_step)
    {
      std::memcpy(ptr, &value, sizeof(double));
    }
  }

  static std::uint64_t packVoxelKey(double x, double y, double z, double inv_leaf, bool is_far)
  {
    constexpr std::int64_t kBias = 1LL << 20;
    constexpr std::uint64_t kMask = (1ULL << 21) - 1ULL;
    const auto ix = static_cast<std::uint64_t>(
                        static_cast<std::int64_t>(std::floor(x * inv_leaf)) + kBias) &
                    kMask;
    const auto iy = static_cast<std::uint64_t>(
                        static_cast<std::int64_t>(std::floor(y * inv_leaf)) + kBias) &
                    kMask;
    const auto iz = static_cast<std::uint64_t>(
                        static_cast<std::int64_t>(std::floor(z * inv_leaf)) + kBias) &
                    kMask;
    return (is_far ? (1ULL << 63) : 0ULL) | (ix << 42) | (iy << 21) | iz;
  }

  void applySmokeModePreset(const std::string &mode_raw, bool log)
  {
    std::string mode = mode_raw;
    std::transform(mode.begin(), mode.end(), mode.begin(), [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
    });
    if (mode == "off" || mode == "none" || mode == "false" || mode == "0")
    {
      smoke_filter_mode_ = "off";
      smoke_filter_enabled_ = false;
    }
    else if (mode == "heavy" || mode == "strong" || mode == "high")
    {
      smoke_filter_mode_ = "heavy";
      smoke_filter_enabled_ = true;
      smoke_intensity_hard_drop_ = 14.0;
      smoke_intensity_soft_max_ = 28.0;
      smoke_min_pts_near_ = 10;
      smoke_min_pts_far_ = 5;
      smoke_min_persist_frames_ = 3;
    }
    else
    {
      smoke_filter_mode_ = "standard";
      smoke_filter_enabled_ = true;
      smoke_intensity_hard_drop_ = 8.0;
      smoke_intensity_soft_max_ = 18.0;
      smoke_min_pts_near_ = 6;
      smoke_min_pts_far_ = 3;
      smoke_min_persist_frames_ = 2;
    }
    if (log)
    {
      RCLCPP_INFO(
          get_logger(),
          "Smoke filter mode switched -> '%s' (enabled=%s, hard<%.1f, soft<%.1f, min_pts=%d/%d, persist>=%d)",
          smoke_filter_mode_.c_str(), smoke_filter_enabled_ ? "true" : "false",
          smoke_intensity_hard_drop_, smoke_intensity_soft_max_,
          smoke_min_pts_near_, smoke_min_pts_far_, smoke_min_persist_frames_);
    }
  }

  static double readNumericField(
      const std::uint8_t *base_ptr, const sensor_msgs::msg::PointField &field,
      std::uint32_t point_step)
  {
    const std::uint8_t *ptr = base_ptr + field.offset;
    switch (field.datatype)
    {
      case sensor_msgs::msg::PointField::FLOAT32:
        if (field.offset + sizeof(float) <= point_step)
        {
          float v = 0.0f;
          std::memcpy(&v, ptr, sizeof(float));
          return static_cast<double>(v);
        }
        break;
      case sensor_msgs::msg::PointField::FLOAT64:
        if (field.offset + sizeof(double) <= point_step)
        {
          double v = 0.0;
          std::memcpy(&v, ptr, sizeof(double));
          return v;
        }
        break;
      case sensor_msgs::msg::PointField::UINT8:
        if (field.offset + sizeof(std::uint8_t) <= point_step)
        {
          return static_cast<double>(*ptr);
        }
        break;
      case sensor_msgs::msg::PointField::UINT16:
        if (field.offset + sizeof(std::uint16_t) <= point_step)
        {
          std::uint16_t v = 0;
          std::memcpy(&v, ptr, sizeof(std::uint16_t));
          return static_cast<double>(v);
        }
        break;
      default:
        break;
    }
    return std::numeric_limits<double>::quiet_NaN();
  }

  struct SmokeCellStat
  {
    int count{0};
    double intensity_sum{0.0};
    bool is_near{true};
    bool has_high_intensity{false};
  };

  struct CandidatePt
  {
    std::size_t src_idx{0};
    double ox{0.0};
    double oy{0.0};
    double oz{0.0};
    double intensity{255.0};
    std::uint64_t density_key{0};
    bool is_far{false};
  };

  void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
  {
    if (!msg || msg->point_step == 0 || msg->data.empty())
    {
      return;
    }

    const auto *fx = findField(*msg, "x");
    const auto *fy = findField(*msg, "y");
    const auto *fz = findField(*msg, "z");
    if (!fx || !fy || !fz)
    {
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Input cloud on '%s' is missing x/y/z fields; ignoring.", input_topic_.c_str());
      return;
    }
    const auto *fi = findField(*msg, "intensity");
    if (!fi)
    {
      fi = findField(*msg, "reflectivity");
    }

    const std::size_t declared_pts =
        static_cast<std::size_t>(msg->width) * static_cast<std::size_t>(msg->height);
    const std::size_t safe_pts = msg->data.size() / msg->point_step;
    const std::size_t total_pts = std::min(declared_pts, safe_pts);

    const double min_r2 = min_range_ * min_range_;
    const double max_r2 = max_range_ * max_range_;
    const bool use_z_crop = z_max_ > z_min_;
    const bool use_voxel = voxel_leaf_size_ > 1e-4;
    const double inv_near_leaf = use_voxel ? (1.0 / voxel_leaf_size_) : 0.0;
    const bool use_far_clamp = far_ray_clamp_range_ > min_range_;
    const double far_r2 = use_far_clamp ? (far_ray_clamp_range_ * far_ray_clamp_range_) : max_r2;
    const double eff_far_leaf = (far_voxel_leaf_size_ > 1e-4) ? far_voxel_leaf_size_ : voxel_leaf_size_;
    const bool use_far_voxel = eff_far_leaf > 1e-4;
    const double inv_far_leaf = use_far_voxel ? (1.0 / eff_far_leaf) : 0.0;
    const bool valid_box = enable_self_filter_ &&
                           self_filter_min_.size() == 3 &&
                           self_filter_max_.size() == 3;
    const bool use_smoke = smoke_filter_enabled_ && (fi != nullptr) && (smoke_density_voxel_ > 0.02);
    const double inv_density_leaf = use_smoke ? (1.0 / smoke_density_voxel_) : 0.0;
    const double smoke_near_r2 = smoke_near_range_ * smoke_near_range_;

    if (use_voxel || use_far_voxel)
    {
      seen_voxels_.clear();
    }

    std::size_t kept = 0;
    std::size_t cropped_self = 0;
    std::size_t dedup_dropped = 0;
    std::size_t smoke_dropped = 0;

    sensor_msgs::msg::PointCloud2 out;
    out.header.frame_id = target_frame_;
    if (restamp_to_now_)
    {
      out.header.stamp = now();
    }
    else
    {
      out.header.stamp = msg->header.stamp;
    }
    out.height = 1;
    out.fields = msg->fields;
    out.is_bigendian = msg->is_bigendian;
    out.point_step = msg->point_step;
    out.is_dense = true;
    out.data.reserve(std::min<std::size_t>(total_pts, 12000) * msg->point_step);

    if (use_smoke)
    {
      // Pass 1: 收集候选点并统计近距 0.12m 密度体素（远距清障射线无条件保留，用来帮 GridMap 射线抹除烟雾残影）
      candidates_.clear();
      candidates_.reserve(std::min<std::size_t>(total_pts, 24000));
      density_stats_.clear();
      density_stats_.reserve(2048);

      for (std::size_t i = 0; i < total_pts; ++i)
      {
        const std::uint8_t *src = msg->data.data() + i * msg->point_step;
        const double x = readFloatField(src, *fx, msg->point_step);
        const double y = readFloatField(src, *fy, msg->point_step);
        const double z = readFloatField(src, *fz, msg->point_step);
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
        {
          continue;
        }
        const double r2 = x * x + y * y + z * z;
        if (r2 < min_r2 || r2 > max_r2)
        {
          continue;
        }
        if (valid_box &&
            x >= self_filter_min_[0] && x <= self_filter_max_[0] &&
            y >= self_filter_min_[1] && y <= self_filter_max_[1] &&
            z >= self_filter_min_[2] && z <= self_filter_max_[2])
        {
          ++cropped_self;
          continue;
        }

        double ox = x;
        double oy = y;
        double oz = z;
        bool is_far = false;
        if (use_far_clamp && r2 > far_r2)
        {
          const double scale = far_ray_clamp_range_ / std::sqrt(r2);
          ox = x * scale;
          oy = y * scale;
          oz = z * scale;
          is_far = true;
        }
        if (use_z_crop && (oz < z_min_ || oz > z_max_))
        {
          continue;
        }

        double inten = readNumericField(src, *fi, msg->point_step);
        if (!std::isfinite(inten))
        {
          inten = 255.0;
        }
        if (!is_far && inten < smoke_intensity_hard_drop_)
        {
          ++smoke_dropped;
          continue;
        }

        CandidatePt cp;
        cp.src_idx = i;
        cp.ox = ox;
        cp.oy = oy;
        cp.oz = oz;
        cp.intensity = inten;
        cp.is_far = is_far;
        if (!is_far)
        {
          cp.density_key = packVoxelKey(ox, oy, oz, inv_density_leaf, false);
          auto &st = density_stats_[cp.density_key];
          st.count += 1;
          st.intensity_sum += inten;
          if (r2 > smoke_near_r2)
          {
            st.is_near = false;
          }
          if (inten >= smoke_intensity_soft_max_)
          {
            st.has_high_intensity = true;
          }
        }
        candidates_.push_back(cp);
      }

      // 更新本帧低强度密实单元的跨帧持续计数（过滤飘动浓烟团，保留静止深色实体如火盆/深色障碍）
      curr_persist_cells_.clear();
      for (const auto &kv : density_stats_)
      {
        const auto &st = kv.second;
        const int need_pts = st.is_near ? smoke_min_pts_near_ : smoke_min_pts_far_;
        if (st.has_high_intensity || st.count >= need_pts)
        {
          auto it_prev = prev_persist_cells_.find(kv.first);
          const int prev_c = (it_prev != prev_persist_cells_.end()) ? it_prev->second : 0;
          curr_persist_cells_[kv.first] = std::min(prev_c + 1, 100);
        }
      }
      prev_persist_cells_.swap(curr_persist_cells_);

      // Pass 2: 按三层滤烟判定 + 体素去重输出点云
      for (const auto &cp : candidates_)
      {
        if (!cp.is_far && cp.intensity < smoke_intensity_soft_max_)
        {
          const auto &st = density_stats_[cp.density_key];
          const int need_pts = st.is_near ? smoke_min_pts_near_ : smoke_min_pts_far_;
          if (!st.has_high_intensity)
          {
            if (st.count < need_pts)
            {
              ++smoke_dropped;
              continue;
            }
            const auto it_p = prev_persist_cells_.find(cp.density_key);
            const int persist_n = (it_p != prev_persist_cells_.end()) ? it_p->second : 0;
            if (persist_n < smoke_min_persist_frames_)
            {
              ++smoke_dropped;
              continue;
            }
          }
        }

        if (!cp.is_far && use_voxel)
        {
          const auto key = packVoxelKey(cp.ox, cp.oy, cp.oz, inv_near_leaf, false);
          if (!seen_voxels_.insert(key).second)
          {
            ++dedup_dropped;
            continue;
          }
        }
        else if (cp.is_far && use_far_voxel)
        {
          const auto key = packVoxelKey(cp.ox, cp.oy, cp.oz, inv_far_leaf, true);
          if (!seen_voxels_.insert(key).second)
          {
            ++dedup_dropped;
            continue;
          }
        }

        const std::uint8_t *src = msg->data.data() + cp.src_idx * msg->point_step;
        const std::size_t write_offset = out.data.size();
        out.data.insert(out.data.end(), src, src + msg->point_step);
        if (cp.is_far)
        {
          std::uint8_t *dst = out.data.data() + write_offset;
          writeFloatField(dst, *fx, msg->point_step, cp.ox);
          writeFloatField(dst, *fy, msg->point_step, cp.oy);
          writeFloatField(dst, *fz, msg->point_step, cp.oz);
        }
        ++kept;
      }
    }
    else
    {
      for (std::size_t i = 0; i < total_pts; ++i)
      {
        const std::uint8_t *src = msg->data.data() + i * msg->point_step;
        const double x = readFloatField(src, *fx, msg->point_step);
        const double y = readFloatField(src, *fy, msg->point_step);
        const double z = readFloatField(src, *fz, msg->point_step);
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
        {
          continue;
        }

        const double r2 = x * x + y * y + z * z;
        if (r2 < min_r2 || r2 > max_r2)
        {
          continue;
        }

        if (valid_box &&
            x >= self_filter_min_[0] && x <= self_filter_max_[0] &&
            y >= self_filter_min_[1] && y <= self_filter_max_[1] &&
            z >= self_filter_min_[2] && z <= self_filter_max_[2])
        {
          ++cropped_self;
          continue;
        }

        double ox = x;
        double oy = y;
        double oz = z;
        bool is_far = false;
        if (use_far_clamp && r2 > far_r2)
        {
          const double scale = far_ray_clamp_range_ / std::sqrt(r2);
          ox = x * scale;
          oy = y * scale;
          oz = z * scale;
          is_far = true;
        }

        if (use_z_crop && (oz < z_min_ || oz > z_max_))
        {
          continue;
        }

        if (!is_far && use_voxel)
        {
          const auto key = packVoxelKey(ox, oy, oz, inv_near_leaf, false);
          if (!seen_voxels_.insert(key).second)
          {
            ++dedup_dropped;
            continue;
          }
        }
        else if (is_far && use_far_voxel)
        {
          const auto key = packVoxelKey(ox, oy, oz, inv_far_leaf, true);
          if (!seen_voxels_.insert(key).second)
          {
            ++dedup_dropped;
            continue;
          }
        }

        const std::size_t write_offset = out.data.size();
        out.data.insert(out.data.end(), src, src + msg->point_step);
        if (is_far)
        {
          std::uint8_t *dst = out.data.data() + write_offset;
          writeFloatField(dst, *fx, msg->point_step, ox);
          writeFloatField(dst, *fy, msg->point_step, oy);
          writeFloatField(dst, *fz, msg->point_step, oz);
        }
        ++kept;
      }
    }

    out.width = static_cast<std::uint32_t>(kept);
    out.row_step = out.width * out.point_step;
    pub_->publish(out);

    ++frame_count_;
    if (frame_count_ == 1 || frame_count_ % 100 == 0)
    {
      RCLCPP_INFO(
          get_logger(),
          "Filtered base_link cloud #%zu (smoke=%s): %zu -> %zu pts "
          "(self=%zu, smoke_dropped=%zu, voxel_dedup=%zu)",
          frame_count_, smoke_filter_mode_.c_str(), total_pts, kept,
          cropped_self, smoke_dropped, dedup_dropped);
    }
  }

  std::string input_topic_;
  std::string output_topic_;
  std::string target_frame_;
  bool input_qos_best_effort_{true};
  bool output_qos_reliable_{true};
  bool restamp_to_now_{false};
  double min_range_{0.22};
  double max_range_{30.0};
  double z_min_{-1.6};
  double z_max_{1.6};
  double voxel_leaf_size_{0.05};
  double far_ray_clamp_range_{5.3};
  double far_voxel_leaf_size_{0.15};
  int pub_queue_depth_{2};
  bool enable_self_filter_{true};
  std::vector<double> self_filter_min_;
  std::vector<double> self_filter_max_;
  std::string smoke_filter_mode_{"standard"};
  bool smoke_filter_enabled_{true};
  double smoke_density_voxel_{0.12};
  double smoke_near_range_{3.0};
  double smoke_intensity_hard_drop_{8.0};
  double smoke_intensity_soft_max_{18.0};
  int smoke_min_pts_near_{6};
  int smoke_min_pts_far_{3};
  int smoke_min_persist_frames_{2};
  std::unordered_set<std::uint64_t> seen_voxels_;
  std::vector<CandidatePt> candidates_;
  std::unordered_map<std::uint64_t, SmokeCellStat> density_stats_;
  std::unordered_map<std::uint64_t, int> prev_persist_cells_;
  std::unordered_map<std::uint64_t, int> curr_persist_cells_;
  std::size_t frame_count_{0};

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr smoke_mode_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
};

}  // namespace scan_planner

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<scan_planner::BaseLinkCloudFilterNode>());
  rclcpp::shutdown();
  return 0;
}
