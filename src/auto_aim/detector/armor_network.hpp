#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace pure::autoaim::detector {

  /** @brief RobotPilots 装甲板网络输出契约，不适用于普通 YOLO 检测模型。 */
  enum class ArmorModel {
    kRobotPilotsV5,
    kRobotPilotsV8,
    kRobotPilotsRuneV8  ///< 独立五关键点符模型 [1,18,N]。
  };

  /** @brief 三个推理后端共用的模型与后处理配置。 */
  struct NetworkOptions {
    std::filesystem::path
        model_path;  ///< ONNX、OpenVINO IR 或 TensorRT engine。
    ArmorModel model{ArmorModel::kRobotPilotsV8};  ///< V8 为 [1,21,N]。
    int input_width{640}, input_height{480};  ///< 固定 NCHW 输入，batch=1。
    double input_scale{1.0 / 255.0};   ///< RGB 像素乘数，须与导出模型一致。
    double confidence_threshold{0.5};  ///< (0,1)。
    double keypoint_threshold{0.5};    ///< 符模型五点均须达到此置信度。
    double rune_nms_distance_px{30};   ///< 原图符叶中心距离抑制门限。
    double nms_threshold{0.2};         ///< IoU 阈值，(0,1]。
    std::size_t max_detections{32};    ///< NMS 后输出上限。
    int target_color{-1};  ///< -1 保留蓝红白；0 蓝、1 红、2 白；紫色始终丢弃。
    std::string device{"CPU"};  ///< OpenVINO 设备；TensorRT 使用 device_id。
    int device_id{0};           ///< CUDA 设备编号。
    int num_threads{1};         ///< ONNX Runtime CPU intra-op 线程数。
  };

  /** @brief 连续的单精度张量；引擎负责转换 FP16 输入输出。 */
  struct Tensor {
    std::vector<std::int64_t> shape;  ///< 按模型端口定义的维度。
    std::vector<float> values;        ///< 拥有数据，不借用 SDK 请求缓冲。
  };

  /** @brief 非拥有图像视图，调用期间像素必须有效。 */
  struct ImageView {
    const std::uint8_t* data{nullptr};  ///< 图像首地址。
    int width{0}, height{0};            ///< 像素尺寸。
    std::size_t stride{0};              ///< 行跨度，字节。
    int channels{3};                    ///< 1 为灰度，3 为 RGB 或 BGR。
    bool bgr{false};                    ///< 三通道时是否需要 BGR → RGB。
  };

  /** @brief 同一帧预处理结果及坐标还原参数。 */
  struct NetworkInput {
    Tensor tensor;           ///< RGB、NCHW、float、乘 input_scale。
    double scale{1};         ///< 等比例缩放系数。
    int pad_x{0}, pad_y{0};  ///< 居中填充偏移，像素。
    int origin_width{0}, origin_height{0};  ///< 原图尺寸，像素。
  };

  /** @brief 解码后的目标；装甲板 LT/LB/RB/RT，符 top/left/R/right/bottom。 */
  struct ArmorDetection {
    std::array<std::array<double, 2>, 5> points{};  ///< 原图像素坐标。
    std::size_t point_count{4};                     ///< 装甲板 4 点；符 5 点。
    double confidence{0};                           ///< [0,1]。
    int class_id{-1}, color_id{-1};                 ///< 上游类别与颜色编号。
  };

  /** @brief 校验数值配置；不读取模型、不初始化设备，失败抛 invalid_argument。
   */
  void validate(const NetworkOptions& options);

  /** @brief 计算张量元素数，拒绝非正维度及乘法溢出。 */
  std::size_t elementCount(const std::vector<std::int64_t>& shape);

  /** @brief 检查输入是否匹配配置；负维度作为动态维度，失败抛异常。 */
  void validateInputShape(const std::vector<std::int64_t>& shape,
                          const NetworkOptions& options);

  /** @brief 校验 batch=1 的 V5 [1,N,22] / V8 [1,21,N] 输出。 */
  void validateOutputShape(const std::vector<std::int64_t>& shape,
                           ArmorModel model);

  /** @brief RGB 转换、双线性缩放、居中填充 124 与 NCHW 像素缩放。
   * @pre options 已经 validate 校验；ImageView 数据长度由调用者检查。
   */
  NetworkInput preprocess(const ImageView& image,
                          const NetworkOptions& options);

  /** @brief 按 RobotPilots 契约解码、还原四角点并执行跨类别 NMS。
   * @pre options 已经 validate 校验。
   * @throws std::invalid_argument 输出张量形状或缓冲长度错误。
   * @note 不包含上游的白色装甲板历史关联策略；按 target_color 静态筛选。
   */
  std::vector<ArmorDetection> postprocess(const Tensor& output,
                                          const NetworkInput& input,
                                          const NetworkOptions& options);

  /** @brief IEEE 754 binary16 转 float，保留无穷与 NaN。 */
  float halfToFloat(std::uint16_t value) noexcept;

  /** @brief float 转 binary16，按最近值、偶数舍入。 */
  std::uint16_t floatToHalf(float value) noexcept;

  /** @brief 独占同步推理会话；实例不得并发调用，输入输出均为自有缓冲。 */
  class InferenceEngine {
  public:
    virtual ~InferenceEngine() = default;
    /** @brief 执行 batch=1 推理；失败抛异常，不返回伪造空检测。 */
    virtual Tensor infer(const Tensor& input) = 0;
  };

  /** @brief 创建 TensorRT 10+ 会话与 CUDA 缓冲；不可用或初始化失败抛异常。 */
  std::unique_ptr<InferenceEngine> makeTensorRtEngine(
      const NetworkOptions& options);
  /** @brief 创建 ONNX Runtime CPU 会话并启用图优化；失败抛异常。 */
  std::unique_ptr<InferenceEngine> makeOnnxRuntimeEngine(
      const NetworkOptions& options);
  /** @brief 在配置设备上编译 OpenVINO 模型并创建同步请求；失败抛异常。 */
  std::unique_ptr<InferenceEngine> makeOpenVinoEngine(
      const NetworkOptions& options);

}  // namespace pure::autoaim::detector
