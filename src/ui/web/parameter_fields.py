"""从 YAML 语法树生成表单，并仅替换被修改的值，保留注释和布局。"""
import json
import math
import re

import yaml
from yaml.nodes import MappingNode, ScalarNode, SequenceNode

LABELS = {
    'mode': '运行模式', 'motion': '运动模式', 'occupancy_mapping': '启用占据地图',
    'web_goals': '接受网页导航目标', 'slam': '定位算法', 'planner': '规划算法',
    'controller': '控制算法', 'dynamic_obstacles': '动态障碍检测', 'decision_hz': '决策频率',
    'global_planning_hz': '全局规划频率', 'local_planning_hz': '局部规划频率',
    'prior_map': '先验地图', 'output_map': '建图输出路径', 'backend': '设备后端',
    'scans': '离线扫描文件', 'debug_snapshot': '调试快照路径', 'type': '输入类型',
    'driver_config': '雷达驱动配置', 'scan_duration_ms': '扫描周期',
    'min_range_m': '最小测距', 'max_range_m': '最大测距', 'point_stride': '点云采样步长',
    'max_imu_gap_ms': '最大 IMU 间隔', 'max_packet_gap_ms': '最大数据包间隔',
    'modules': '启用驱动', 'version': '配置版本', 'algorithm': '算法标识',
    'transport': '连接方式', 'serial_number': '相机序列号', 'camera_ip': '相机 IP',
    'device_index': '设备编号', 'pixel_format': '像素格式', 'frame_rate': '帧率',
    'exposure_us': '曝光时间', 'gain': '增益', 'white_balance': '白平衡模式',
    'trigger_mode': '启用触发模式', 'trigger_source': '触发源',
    'trigger_activation': '触发方式', 'timeout_ms': '读取超时',
    'shm_name': '共享内存名称', 'max_frame_bytes': '最大帧缓冲',
    'sdk_config': 'SDK 配置文件', 'shm_capacity': '共享内存容量',
    'point_cloud': '发布点云', 'imu': '发布 IMU', 'verbose': '详细日志',
    'device': '串口设备', 'baud': '波特率', 'capacity': '缓冲容量',
    'position_m': '平移位置', 'orientation_xyzw': '旋转四元数',
    'gravity_mps2': '重力加速度', 'max_gap_s': '最大 IMU 间隔',
    'voxel_size_m': '体素大小', 'index_resolution_m': '配准索引分辨率', 'max_points': '最大地图点数',
    'max_distance_m': '最大匹配距离', 'plane_tolerance_m': '平面容差',
    'plane_eigenvalue_ratio': '平面特征值比例', 'min_matches': '最少匹配点数',
    'validity_ms': '状态有效期', 'iterations': '迭代次数',
    'imu_model': 'IMU 状态模型', 'gyro_saturation_rps': '陀螺仪饱和角速度',
    'acceleration_saturation_mps2': '加速度计饱和加速度',
    'convergence_epsilon': '收敛阈值', 'measurement_variance': '测量方差',
    'initial_covariance': '初始协方差', 'gyro_variance': '陀螺仪方差',
    'acceleration_variance': '加速度方差', 'gyro_bias_variance': '陀螺仪偏置方差',
    'acceleration_bias_variance': '加速度偏置方差', 'resolution': '地图分辨率',
    'inflation_resolution': '膨胀分辨率', 'map_size': '地图尺寸',
    'enable': '启用', 'threshold': '地图滑动阈值', 'inflation_step': '膨胀步数',
    'unk_inflation_en': '启用未知区域膨胀', 'frontier_extraction_en': '启用边界提取',
    'point_filt_num': '点云过滤数量', 'intensity_thresh': '强度阈值',
    'virtual_ground_height': '虚拟地面高度', 'virtual_ceil_height': '虚拟天花板高度',
    'batch_update_size': '批量更新数', 'ray_range': '射线范围',
    'local_update_box': '局部更新尺寸', 'p_hit': '命中概率', 'p_miss': '未命中概率',
    'p_min': '概率下限', 'p_max': '概率上限', 'p_occ': '占据阈值',
    'p_free': '空闲阈值', 'unk_thresh': '未知区域阈值',
    'frequency_hz': '运行频率', 'validity_s': '规划有效期',
    'max_cell_age_s': '最大网格年龄', 'cruise_speed_mps': '巡航速度',
    'smoothing_samples': '平滑采样数', 'lookahead_m': '前瞻距离',
    'mppi_samples': '每轮采样轨迹数', 'mppi_iterations': '优化迭代次数',
    'mppi_temperature': '权重温度', 'mppi_noise_std_mps': '速度扰动标准差',
    'max_acceleration_mps2': '最大加速度', 'safe_distance_m': 'ESDF 安全距离',
    'shape_iterations': '形状阶段迭代', 'refine_iterations': '精修阶段迭代',
    'integral_samples': '每段积分采样', 'time_resolution_s': '路点时间间隔',
    'max_waypoints': '最大路点数', 'obstacle_weight': '避障代价权重',
    'feasibility_weight': '动力学代价权重', 'time_weight': '时间代价权重',
    'position_tolerance_m': '位置容差', 'translation_kp': '平移比例 Kp',
    'translation_ki': '平移积分 Ki', 'translation_kd': '平移微分 Kd',
    'rotation_kp': '旋转比例 Kp', 'rotation_ki': '旋转积分 Ki',
    'rotation_kd': '旋转微分 Kd', 'horizon': '预测步数', 'step_s': '预测时间步长',
    'position_weight': '位置权重', 'heading_weight': '航向权重',
    'velocity_weight': '速度权重', 'slew_weight': '变化率权重',
    'terminal_weight': '终点权重', 'tolerance': '求解容差',
    'use_sim': '使用仿真', 'name': '进程名称', 'enabled': '启用',
    'executable': '可执行程序', 'config': '配置文件', 'args': '启动参数',
    'target_offset_m': '目标初始相对位置', 'lateral_amplitude_m': '横向运动幅度', 'vertical_amplitude_m': '竖向运动幅度', 'period_s': '运动周期', 'dropout_start_s': '遮断开始时间', 'dropout_duration_s': '遮断持续时间', 'target_width_m': '目标实际宽度', 'target_height_m': '目标实际高度',
    'snapshot': '导航快照', 'autoaim_snapshot': '自瞄快照', 'autoaim_port': '自瞄监听端口', 'host': '监听地址', 'port': '监听端口',
    'world': '仿真世界', 'model': '机器人模型', 'step_size_s': '仿真步长',
    'chassis_link': '受控底盘刚体', 'lidar_link': '雷达挂载刚体',
    'base_height_m': '底盘原点到足底高度', 'render_sensors': '启用 GPU 仿真传感器',
    'detector': '检测算法', 'predictor': '跟踪算法', 'gimbal': '云台解算算法',
    'target_rgb': '目标颜色 RGB', 'target_size_m': '目标实际尺寸',
    'max_prediction_s': '最大预测时长', 'process_noise': '过程噪声',
    'measurement_noise': '测量噪声', 'gate_distance_m': '关联门限',
    'min_confidence': '最低置信度', 'min_area': '最小连通域面积',
    'max_detections': '最大检测数', 'gimbal_offset_m': '云台安装偏移',
    'max_yaw_rate_rps': '偏航速度上限', 'max_pitch_rate_rps': '俯仰速度上限',
    'max_feedback_age_s': '反馈最大年龄', 'reset_interval_s': '长间隔重置阈值',
    'initial_speed_mps': '弹丸初速', 'launch_latency_s': '发射延迟',
    'lidar_assist': '启用雷达动态航迹辅助', 'lidar_noise_m': '雷达点簇位置噪声',
    'lidar_delay_s': '雷达航迹延迟', 'max_age_s': '最大数据年龄',
    'association_gate_m': '航迹关联门限', 'velocity_noise_mps': '速度伪量测噪声',
    'max_hold_s': '雷达辅助保持时长',
    'muzzle_offset_m': '枪口附加偏移', 'max_flight_time_s': '最大飞行时间',
    'fire_tolerance_rad': '发射对准容差', 'max_target_age_s': '目标最大年龄',
    'kp': '比例增益 Kp', 'ki': '积分增益 Ki', 'kd': '微分增益 Kd',
    'integral_limit_rps': '积分项上限', 'response_time_s': '速度环响应时间常数',
    'angle_weight': '角度误差权重', 'rate_weight': '角速度误差权重',
    'effort_weight': '指令幅值权重',
    'model_path': '检测模型路径', 'model_format': '模型输出格式',
    'input_width': '模型输入宽度', 'input_height': '模型输入高度',
    'input_scale': '输入像素缩放', 'confidence_threshold': '检测置信度阈值',
    'nms_threshold': 'NMS 交并比阈值', 'target_color': '检测颜色',
    'device_id': 'CUDA 设备编号', 'num_threads': 'CPU 推理线程数',
    'small_armor_size_m': '小装甲板宽高', 'large_armor_size_m': '大装甲板宽高',
    'large_class_ids': '大装甲板类别', 'max_reprojection_error_px': '重投影误差上限',
    'min_tracking_frames': '建立跟踪所需帧数', 'initial_radius_m': '半径初值',
    'initial_radius_std_m': '半径初始标准差', 'initial_height_std_m': '高度差初始标准差',
    'acceleration_std': '平移加速度谱幅', 'angular_acceleration_std': '角加速度谱幅',
    'geometry_process_std': '几何参数随机游走谱幅', 'position_std_m': '位置量测标准差',
    'yaw_std_rad': '朝向量测标准差', 'gate_yaw_rad': '朝向关联门限',
    'gate_mahalanobis_sq': '马氏距离平方门限', 'min_radius_m': '最小半径',
    'max_radius_m': '最大半径', 'max_height_difference_m': '最大高度差绝对值',
    'radius_ready_std_m': '半径就绪标准差', 'height_ready_std_m': '高度差就绪标准差',
    'min_geometry_observations': '每组最少几何观测数',
}
GROUPS = {
    'algorithms': '算法选择', 'scheduling': '调度频率', 'input': '雷达输入',
    'frames': '坐标变换', 'initial_pose': '初始位姿', 'lidar_in_base': '雷达到车体外参',
    'imu': '惯性测量', 'map': '地图', 'matching': '匹配', 'state': '状态',
    'solver': '求解器', 'noise': '噪声', 'rog_map': '占据地图',
    'map_sliding': '地图滑动', 'raycasting': '射线更新', 'esdf': '距离场',
    'visual': '本地界面', 'web': '网页服务',
    'filter': '整车滤波与几何参数',
    'control': '云台控制约束', 'pid': 'PID 参数', 'mpc': 'MPC 参数',
    'ballistics': '弹道与发射许可',
    'lidar_assist': '雷达动态航迹辅助',
    'yaw': '偏航轴', 'pitch': '俯仰轴',
    'special_targets': '并行目标预测', 'outpost': '前哨站运动', 'rune': '能量机关几何',
}
OPTIONS = {
    'mode': [('mapping', '建图'), ('navigation', '导航')],
    'motion': [('remote', '遥控'), ('autonomous', '自主')],
    'slam': [('pointlio', 'Point-LIO'), ('superlio', 'Super-LIO'), ('fasterlio', 'Faster-LIO'), ('fastlio2', 'FAST-LIO2')],
    'planner': [('grid_esdf_ego', '2D ESDF + EGO Local'),
                ('grid_esdf_minco', '2D ESDF + MINCO Local'),
                ('grid_esdf_minco_opt', '2D ESDF + MINCO Opt Local'),
                ('grid_esdf_neupan', '2D ESDF + NeuPAN Local'),
                ('grid_esdf_mppi', '2D ESDF + MPPI Local'),
                ('astar', 'A*'), ('astar_bspline', 'A* B-Spline'),
                ('pct', 'PCT 分层规划'), ('jps', 'JPS'), ('jps_bspline', 'JPS B-Spline')],
    'controller': [('omni_pid', '全向 PID'), ('mpc', 'MPC')],
    'dynamic_obstacles': [('hybrid', 'M-Detector + 聚类混合'), ('cluster_tracker', '地面聚类跟踪'), ('m_detector', 'M-detector 遮挡分割')],
    'imu_model': [('input', '24 维输入状态'), ('output', '30 维输出状态')],
    'detector': [('color_detector', '颜色阈值检测'), ('cuda', 'TensorRT / CUDA'),
                 ('onnxruntime', 'ONNX Runtime'), ('openvino', 'OpenVINO')],
    'model_format': [('robotpilots_v5', 'RobotPilots V5'), ('robotpilots_v8', 'RobotPilots V8'),
                     ('robotpilots_rune_v8', 'RobotPilots 五点能量机关')],
    'target_color': [(-1, '蓝、红、白'), (0, '蓝色'), (1, '红色'), (2, '白色')],
    'predictor': [('constant_velocity', '恒速卡尔曼跟踪'), ('vehicle_ekf', '11 维整车 EKF'), ('outpost', '三板前哨站'),
                  ('rune_small', '小能量机关'), ('rune_large', '大能量机关')],
    'rune_detector': [('rune_onnxruntime', '能量机关 · ONNX Runtime'),
                      ('rune_openvino', '能量机关 · OpenVINO'), ('rune_cuda', '能量机关 · TensorRT')],
    'gimbal': [('gimbal', '几何云台解算'), ('gimbal_pid', '云台 PID 速度控制'),
               ('gimbal_mpc', '云台 MPC 速度控制'),
               ('gimbal_ballistic', '弹道拦截与发射许可')],
    'transport': [('usb', 'USB'), ('gige', 'GigE')],
    'white_balance': [(-1, '保留当前设置'), (0, '关闭'), (1, '连续'), (2, '单次')],
    'baud': [(v, str(v)) for v in (9600, 19200, 38400, 57600, 115200, 230400)],
    'modules': [('livox', 'Livox 雷达'), ('hik', '海康相机'), ('serial', '底盘串口')],
}
UNITS = {'frame_rate': 'fps', 'exposure_us': 'μs', 'timeout_ms': 'ms',
         'gain': 'dB', 'max_frame_bytes': 'bytes', 'gravity_mps2': 'm/s²',
         'resolution': 'm', 'inflation_resolution': 'm', 'map_size': 'm',
         'threshold': 'm', 'virtual_ground_height': 'm', 'virtual_ceil_height': 'm',
         'ray_range': 'm', 'local_update_box': 'm',
         'small_armor_size_m': 'm', 'large_armor_size_m': 'm',
         'initial_radius_m': 'm', 'initial_radius_std_m': 'm',
         'initial_height_std_m': 'm', 'position_std_m': 'm',
         'min_radius_m': 'm', 'max_radius_m': 'm', 'max_height_difference_m': 'm',
         'radius_ready_std_m': 'm', 'height_ready_std_m': 'm',
         'yaw_std_rad': 'rad', 'gate_yaw_rad': 'rad',
         'fire_tolerance_rad': 'rad',
         'max_reprojection_error_px': 'px', 'max_prediction_s': 's',
         'max_yaw_rate_rps': 'rad/s', 'max_pitch_rate_rps': 'rad/s',
         'integral_limit_rps': 'rad/s', 'max_acceleration_mps2': 'm/s²'}
INTEGER_FIELDS = {
    'version', 'device_index', 'white_balance', 'trigger_source', 'trigger_activation',
    'timeout_ms', 'max_frame_bytes', 'shm_capacity', 'baud', 'capacity', 'point_stride',
    'max_points', 'min_matches', 'iterations', 'inflation_step', 'point_filt_num',
    'batch_update_size', 'smoothing_samples', 'horizon', 'port', 'autoaim_port',
    'mppi_samples', 'mppi_iterations', 'shape_iterations', 'refine_iterations',
    'integral_samples', 'max_waypoints',
    'input_width', 'input_height', 'device_id', 'num_threads', 'max_detections', 'target_color',
    'min_tracking_frames', 'min_geometry_observations', 'large_class_ids',
}
NUMERIC = re.compile(r'^[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?$')


FIELD_GROUPS = {
    'hik': {
        '设备连接': ['transport', 'serial_number', 'camera_ip', 'device_index'],
        '图像采集': ['pixel_format', 'frame_rate', 'exposure_us', 'gain', 'white_balance', 'timeout_ms'],
        '触发设置': ['trigger_mode', 'trigger_source', 'trigger_activation'],
        '共享内存': ['shm_name', 'max_frame_bytes'],
    },
    'navigation': {
        '运行模式': ['mode', 'motion', 'occupancy_mapping', 'web_goals'],
        '地图与输入文件': ['prior_map', 'output_map', 'backend', 'scans', 'debug_snapshot'],
    },
    'planner:grid_esdf_mppi': {
        'MPPI 采样与优化': ['mppi_samples', 'mppi_iterations', 'mppi_temperature', 'mppi_noise_std_mps'],
    },
    'planner:grid_esdf_minco_opt': {
        'MINCO 两阶段优化': [
            'max_acceleration_mps2', 'safe_distance_m', 'shape_iterations',
            'refine_iterations', 'integral_samples', 'time_resolution_s',
            'max_waypoints', 'obstacle_weight', 'feasibility_weight',
            'time_weight',
        ],
    },
}


def scalar_value(node):
    tag = node.tag.rsplit(':', 1)[-1]
    if tag == 'bool':
        return node.value.lower() in ('true', 'yes', 'on'), 'boolean'
    if tag in ('int', 'float'):
        value = yaml.safe_load(node.value)
        if not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError('参数包含非有限数值')
        return value, 'integer' if tag == 'int' else 'number'
    if tag == 'null':
        return '', 'string'
    if tag != 'str':
        raise ValueError('不支持的 YAML 参数类型：' + tag)
    # yaml-cpp 接受 1e-05，PyYAML 的旧版隐式类型规则可能把它当作字符串。
    if node.style is None and NUMERIC.fullmatch(node.value):
        value = float(node.value)
        if not math.isfinite(value):
            raise ValueError('参数包含非有限数值')
        return value, 'number'
    return node.value, 'string'


def fields_from_yaml(content, kind):
    try:
        # 别名可能使不同字段指向同一段原文，禁止此类有歧义的定点写回。
        if any(isinstance(event, yaml.AliasEvent) for event in yaml.parse(content)):
            raise ValueError('参数表单不支持 YAML 别名，请先展开配置')
        root = yaml.compose(content)
        if not isinstance(root, MappingNode):
            raise ValueError('配置根节点必须是映射')
        fields = []

        def visit(node, path, group, depth=0):
            if depth > 16 or len(fields) > 2048:
                raise ValueError('参数结构过深或字段过多')
            if isinstance(node, MappingNode):
                seen = set()
                for key, child in node.value:
                    if not isinstance(key, ScalarNode) or key.tag != 'tag:yaml.org,2002:str':
                        raise ValueError('参数名必须是字符串')
                    if key.value in seen:
                        raise ValueError('重复参数：' + key.value)
                    seen.add(key.value)
                    next_group = group
                    if isinstance(child, MappingNode):
                        next_group = ' / '.join(filter(None, [group if group != '基本参数' else '',
                                                              GROUPS.get(key.value, key.value)]))
                    visit(child, path + [key.value], next_group, depth + 1)
                return
            if isinstance(node, SequenceNode) and any(not isinstance(n, ScalarNode) for n in node.value):
                for index, child in enumerate(node.value):
                    name = str(index + 1)
                    if isinstance(child, MappingNode):
                        name = next((v.value for k, v in child.value if k.value == 'name'
                                     and isinstance(v, ScalarNode)), name)
                    visit(child, path + [index], '进程 · ' + name, depth + 1)
                return
            name = str(path[-1])
            if isinstance(node, SequenceNode):
                values = [scalar_value(child) for child in node.value]
                numeric = bool(values) and all(t in ('integer', 'number') for _, t in values)
                if not numeric and any(t != 'string' for _, t in values):
                    raise ValueError('不支持混合类型列表：' + name)
                value, field_type = [v for v, _ in values], 'vector' if numeric else 'list'
            elif isinstance(node, ScalarNode):
                value, field_type = scalar_value(node)
            else:
                raise ValueError('不支持的参数结构')
            if field_type in ('integer', 'number'):
                field_type = 'integer' if name in INTEGER_FIELDS else 'number'
            unit = UNITS.get(name, '')
            if not unit:
                unit = next((u for suffix, u in [('_hz', 'Hz'), ('_ms', 'ms'), ('_mps', 'm/s'),
                                                  ('_m', 'm'), ('_s', 's')] if name.endswith(suffix)), '')
            comment = content[node.end_mark.index:].split('\n', 1)[0].strip()
            field = dict(id=json.dumps(path, ensure_ascii=False, separators=(',', ':')),
                         path=path, label=LABELS.get(name, name), group=group,
                         type=field_type, value=value, unit=unit,
                         help=comment[1:].strip() if comment.startswith('#') else '',
                         readonly=name in ('algorithm', 'version'),
                         start=node.start_mark.index, end=node.end_mark.index)
            if name == 'device' and kind == 'detector:openvino':
                field['label'] = 'OpenVINO 推理设备'
            if field['readonly']:
                field['group'] = '系统信息'
            elif len(path) == 1:
                for title, names in FIELD_GROUPS.get(kind, {}).items():
                    if name in names:
                        field['group'] = title
            if name in OPTIONS:
                options = OPTIONS[name]
                if name == 'mode' and kind.startswith('slam:'):
                    options = [('mapping', '建图'), ('localization', '定位')]
                field['options'] = [{'value': v, 'label': label} for v, label in options]
            if isinstance(node, SequenceNode):
                field['block_sequence'] = not node.flow_style
                field['items'] = [(child.start_mark.index, child.end_mark.index) for child in node.value]
            fields.append(field)

        visit(root, [], '基本参数')
        return fields
    except yaml.YAMLError as error:
        raise ValueError('YAML 配置无法生成表单：' + str(error)) from error


def public_fields(content, kind):
    return [{k: v for k, v in field.items() if k not in ('start', 'end', 'items', 'block_sequence')}
            for field in fields_from_yaml(content, kind)]


def patch_fields(content, kind, values):
    if not isinstance(values, dict):
        raise ValueError('values 必须是参数值映射')
    fields = {field['id']: field for field in fields_from_yaml(content, kind)}
    if set(values) - fields.keys():
        raise ValueError('提交包含未知参数')
    patches = []
    for key, value in values.items():
        field = fields[key]
        field_type = field['type']
        label = field['label']
        valid_number = lambda v: type(v) in (int, float) and math.isfinite(v)
        valid = ((field_type == 'boolean' and type(value) is bool)
                 or (field_type == 'integer' and type(value) is int)
                 or (field_type == 'number' and valid_number(value))
                 or (field_type == 'string' and isinstance(value, str))
                 or (field_type == 'list' and isinstance(value, list)
                     and all(isinstance(v, str) for v in value))
                 or (field_type == 'vector' and isinstance(value, list)
                     and len(value) == len(field['value']) and all(valid_number(v) for v in value)))
        if not valid:
            raise ValueError(label + '：参数类型或数量不正确')
        if 'options' in field:
            allowed = [option['value'] for option in field['options']]
            selected = value if field_type == 'list' else [value]
            if any(v not in allowed for v in selected):
                raise ValueError(label + '：请选择支持的选项')
        if field['readonly'] and value != field['value']:
            raise ValueError(label + '：此字段不能修改')
        if value == field['value']:
            continue
        if field_type in ('vector', 'list') and len(value) == len(field['value']):
            for old_value, new_value, (start, end) in zip(field['value'], value, field['items']):
                if old_value != new_value:
                    patches.append((start, end, json.dumps(new_value, ensure_ascii=False, allow_nan=False)))
            continue
        replacement = json.dumps(value, ensure_ascii=False, allow_nan=False)
        if field.get('block_sequence'):
            replacement = '  ' + replacement
        # block 风格的序列/标量节点包含最后换行，替换后保留下一字段的行边界。
        old = content[field['start']:field['end']]
        tail = re.search(r'\n[ \t]*$', old)
        if tail:
            replacement += tail.group()
        patches.append((field['start'], field['end'], replacement))
    for start, end, replacement in sorted(patches, reverse=True):
        content = content[:start] + replacement + content[end:]
    return content
