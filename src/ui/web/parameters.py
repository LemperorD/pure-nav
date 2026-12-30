"""固定配置白名单、原生校验、版本冲突检查和备份式原子保存。"""
import difflib
import hashlib
import os
from pathlib import Path
import stat
import subprocess
import tempfile
import threading
import time

from parameter_fields import public_fields, patch_fields

MAX_CONFIG_BYTES = 256 * 1024
ROOT = Path(__file__).resolve().parents[3]
# 文件位置沿用各模块的 defaultConfigPath，不复制出第二套参数。
CONFIGS = {
    "navigation": ("导航进程", "config/navigation.yaml", "navigation"),
    "driver": ("驱动选择", "config/driver.yaml", "driver"),
    "hik": ("海康相机", "config/driver/hik.yaml", "hik"),
    "livox": ("Livox 雷达", "config/driver/livox.yaml", "livox"),
    "serial": ("底盘串口", "config/driver/serial.yaml", "serial"),
    "pointlio": ("Point-LIO", "config/slam/pointlio.yaml", "slam:pointlio"),
    "superlio": ("Super-LIO", "config/slam/superlio.yaml", "slam:superlio"),
    "fasterlio": ("Faster-LIO", "config/slam/fasterlio.yaml", "slam:fasterlio"),
    "fastlio2": ("FAST-LIO2", "config/slam/fastlio2.yaml", "slam:fastlio2"),
    "rog_map": ("ROG-Map 占据地图", "config/perception/rog_map.yaml", "rog_map"),
    "astar": ("A* 规划", "src/navigation/nav_common/planner/backends/astar/config.yaml", "planner:astar"),
    "astar_bspline": ("A* B-Spline 规划", "src/navigation/nav_common/planner/backends/astar_bspline/config.yaml", "planner:astar_bspline"),
    "pct": ("PCT 分层规划", "src/navigation/nav_common/planner/backends/pct/config.yaml", "planner:pct"),
    "jps": ("JPS 规划", "src/navigation/nav_common/planner/backends/jps/config.yaml", "planner:jps"),
    "grid_esdf_ego": ("2D ESDF + EGO 局部规划", "src/navigation/nav_common/planner/backends/grid_esdf_ego/config.yaml", "planner:grid_esdf_ego"),
    "grid_esdf_minco": ("2D ESDF + MINCO 局部规划", "src/navigation/nav_common/planner/backends/grid_esdf_minco/config.yaml", "planner:grid_esdf_minco"),
    "grid_esdf_minco_opt": ("2D ESDF + MINCO 优化局部规划", "src/navigation/nav_common/planner/backends/grid_esdf_minco_opt/config.yaml", "planner:grid_esdf_minco_opt"),
    "grid_esdf_neupan": ("2D ESDF + NeuPAN 局部规划", "src/navigation/nav_common/planner/backends/grid_esdf_neupan/config.yaml", "planner:grid_esdf_neupan"),
    "grid_esdf_mppi": ("2D ESDF + MPPI 局部规划", "src/navigation/nav_common/planner/backends/grid_esdf_mppi/config.yaml", "planner:grid_esdf_mppi"),
    "jps_bspline": ("JPS B-Spline 规划", "src/navigation/nav_common/planner/backends/jps_bspline/config.yaml", "planner:jps_bspline"),
    "omni_pid": ("全向 PID 控制", "src/navigation/nav_common/controller/backends/omni_pid/config.yaml", "controller:omni_pid"),
    "mpc": ("MPC 控制", "src/navigation/nav_common/controller/backends/mpc/config.yaml", "controller:mpc"),
    "autoaim": ("自瞄进程", "config/autoaim.yaml", "autoaim"),
    "color_detector": ("自瞄颜色检测", "src/auto_aim/autoaim_common/detector/backends/color_detector/config.yaml", "detector:color_detector"),
    "cuda": ("装甲板检测 · TensorRT/CUDA", "src/auto_aim/autoaim_common/detector/backends/cuda/config.yaml", "detector:cuda"),
    "onnxruntime": ("装甲板检测 · ONNX Runtime", "src/auto_aim/autoaim_common/detector/backends/onnxruntime/config.yaml", "detector:onnxruntime"),
    "openvino": ("装甲板检测 · OpenVINO", "src/auto_aim/autoaim_common/detector/backends/openvino/config.yaml", "detector:openvino"),
    "rune_onnxruntime": ("能量机关检测 · ONNX Runtime", "src/auto_aim/autoaim_common/detector/backends/rune_onnxruntime/config.yaml", "detector:rune_onnxruntime"),
    "rune_openvino": ("能量机关检测 · OpenVINO", "src/auto_aim/autoaim_common/detector/backends/rune_openvino/config.yaml", "detector:rune_openvino"),
    "rune_cuda": ("能量机关检测 · TensorRT", "src/auto_aim/autoaim_common/detector/backends/rune_cuda/config.yaml", "detector:rune_cuda"),
    "outpost": ("前哨站预测", "src/auto_aim/autoaim_common/tracker/backends/outpost/config.yaml", "tracker:outpost"),
    "rune_small": ("小能量机关预测", "src/auto_aim/autoaim_common/tracker/backends/rune_small/config.yaml", "tracker:rune_small"),
    "rune_large": ("大能量机关预测", "src/auto_aim/autoaim_common/tracker/backends/rune_large/config.yaml", "tracker:rune_large"),
    "constant_velocity": ("自瞄恒速跟踪", "src/auto_aim/autoaim_common/tracker/backends/constant_velocity/config.yaml", "tracker:constant_velocity"),
    "vehicle_ekf": ("自瞄整车 EKF", "src/auto_aim/autoaim_common/tracker/backends/vehicle_ekf/config.yaml", "tracker:vehicle_ekf"),
    "gimbal": ("自瞄云台解算", "src/auto_aim/autoaim_common/solver/backends/gimbal/config.yaml", "solver:gimbal"),
    "gimbal_ballistic": ("云台弹道与发射许可", "src/auto_aim/autoaim_common/solver/backends/gimbal_ballistic/config.yaml", "solver:gimbal_ballistic"),
    "gimbal_pid": ("云台 PID 控制", "src/auto_aim/autoaim_common/solver/backends/gimbal_pid/config.yaml", "solver:gimbal_pid"),
    "gimbal_mpc": ("云台 MPC 控制", "src/auto_aim/autoaim_common/solver/backends/gimbal_mpc/config.yaml", "solver:gimbal_mpc"),
    "processes": ("进程总入口", "config/pure_nav.yaml", "processes"),
    "ui": ("调试界面", "config/ui.yaml", "ui"),
    "simulation_autoaim": ("自瞄虚拟相机仿真", "config/simulation/autoaim.yaml", "simulation_autoaim"),
    "simulation": ("guganav 场景仿真", "config/simulation.yaml", "simulation"),
}


AUTOAIM_IDS = {key for key, value in CONFIGS.items()
               if value[1].startswith("src/auto_aim/") or key in {"autoaim", "simulation_autoaim"}}
# 相机、驱动入口、进程入口和 UI 为两套工作台共用配置。
SHARED_IDS = {"driver", "hik", "processes", "ui"}


class ConflictError(ValueError):
    """页面持有的文件版本已过期。"""


def revision(raw):
    return hashlib.sha256(raw).hexdigest()


class ParameterStore:
    def __init__(self, root=ROOT, validator=None, workspace=None):
        self.root = Path(root).resolve()
        self.validator = Path(validator) if validator else self.root / "bin/pure_nav_config_check"
        self.lock = threading.Lock()
        self.allowed = (set(CONFIGS) if workspace is None else
                        AUTOAIM_IDS | SHARED_IDS if workspace == "autoaim" else
                        set(CONFIGS) - AUTOAIM_IDS)

    def catalog(self):
        return [{"id": key, "name": value[0], "path": value[1]}
                for key, value in CONFIGS.items() if key in self.allowed]

    def target(self, key):
        if key not in self.allowed:
            raise ValueError("未知参数文件")
        path = self.root / CONFIGS[key][1]
        # 不允许固定白名单路径被符号链接重定向。
        if path.resolve() != path or not path.is_file():
            raise ValueError("参数文件不存在或包含符号链接")
        if path.stat().st_nlink != 1:
            raise ValueError("参数文件存在硬链接，拒绝替换")
        return path

    def read(self, key):
        raw = self.target(key).read_bytes()
        if len(raw) > MAX_CONFIG_BYTES:
            raise ValueError("参数文件超过 256 KiB")
        content = raw.decode("utf-8")
        return {"id": key, "content": content, "revision": revision(raw),
                "fields": public_fields(content, CONFIGS[key][2])}

    def update(self, request, save=False):
        if (not isinstance(request, dict)
                or set(request) not in ({"id", "content", "revision"}, {"id", "values", "revision"})
                or not isinstance(request["id"], str)
                or not isinstance(request["revision"], str)):
            raise ValueError("需要 id、revision 和 values 参数映射")
        with self.lock:
            key = request["id"]
            path = self.target(key)
            original = path.read_bytes()
            if revision(original) != request["revision"]:
                raise ConflictError("文件已被其他页面或程序修改。请重新读取后合并修改。")
            if "values" in request:
                content = patch_fields(original.decode("utf-8"), CONFIGS[key][2], request["values"])
            else:
                content = request["content"]
            if not isinstance(content, str):
                raise ValueError("参数内容必须是字符串")
            raw = content.encode("utf-8")
            if not raw or len(raw) > MAX_CONFIG_BYTES or "\0" in content:
                raise ValueError("参数内容为空、含空字符或超过 256 KiB")
            # 同目录临时文件保留 YAML 相对路径语义；不向真实文件试写无效配置。
            fd, temporary = tempfile.mkstemp(prefix=".parameter-", suffix=".yaml", dir=path.parent)
            try:
                with os.fdopen(fd, "wb") as output:
                    output.write(raw)
                    output.flush()
                    os.fsync(output.fileno())
                kind = CONFIGS[key][2]
                if kind == "ui":
                    command = [str(self.validator.with_name("pure_nav_ui_process")),
                               "--config", temporary, "--check-config"]
                else:
                    command = [str(self.validator), kind, temporary, str(path)]
                try:
                    result = subprocess.run(command, capture_output=True, text=True,
                                            timeout=10, cwd=self.root)
                except FileNotFoundError as error:
                    raise RuntimeError("校验程序未构建，请运行 bash scripts/autoBuild.sh project") from error
                except subprocess.TimeoutExpired as error:
                    raise RuntimeError("参数校验超时，文件未保存") from error
                if result.returncode:
                    error = (result.stderr or result.stdout or "配置校验失败").strip()
                    raise ValueError(error.replace(temporary, CONFIGS[key][1])[:8000])
                changes = "".join(difflib.unified_diff(
                    original.decode("utf-8").splitlines(keepends=True),
                    content.splitlines(keepends=True), fromfile="当前文件", tofile="修改后"))
                response = {"valid": True, "saved": False, "diff": changes,
                            "revision": request["revision"],
                            "fields": public_fields(content, CONFIGS[key][2])}
                if not save or original == raw:
                    return response
                # 校验期间外部编辑也必须触发冲突；服务内并发由 lock 串行化。
                if self.target(key).read_bytes() != original:
                    raise ConflictError("校验期间文件发生变化，请重新读取。")
                backup_dir = self.root / "run/parameter_backups"
                backup_dir.mkdir(parents=True, exist_ok=True)
                if backup_dir.resolve() != backup_dir:
                    raise ValueError("备份目录包含符号链接")
                backup = backup_dir / f"{key}-{time.time_ns()}.yaml"
                with backup.open("xb") as output:
                    output.write(original)
                    output.flush()
                    os.fsync(output.fileno())
                os.chmod(temporary, stat.S_IMODE(path.stat().st_mode))
                os.replace(temporary, path)
                response.update(saved=True, revision=revision(raw),
                                backup=str(backup.relative_to(self.root)))
                return response
            finally:
                if os.path.exists(temporary):
                    os.unlink(temporary)
