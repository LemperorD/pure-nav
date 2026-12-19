#!/usr/bin/env python3
"""从公共头更新专题 API 附录与离线 HTML，需要 python3-markdown。"""
from apiDocsCommon import update_reference

HEADERS = [
    'src/core/data/type_alias.hpp',
    'src/core/data/autoaim_ds.hpp',
    'src/core/factory/abstract.hpp',
    'src/core/factory/autoaim_factory.hpp',
    'src/auto_aim/autoaim_common/detector.hpp',
    'src/auto_aim/autoaim_common/tracker.hpp',
    'src/auto_aim/autoaim_common/solver.hpp',
    'src/auto_aim/autoaim_common/runtime/autoaim_backend.hpp',
    'src/auto_aim/autoaim_common/runtime/autoaim_config.hpp',
    'src/auto_aim/detector/color_detector.hpp',
    'src/auto_aim/predictor/constant_velocity.hpp',
    'src/auto_aim/predictor/vehicle_ekf.hpp',
    'src/auto_aim/predictor/armor_pose.hpp',
    'src/auto_aim/gimbal/gimbal_solver.hpp',
    'src/auto_aim/gimbal/ballistics.hpp',
    'src/auto_aim/gimbal/pid_controller.hpp',
    'src/auto_aim/gimbal/mpc_controller.hpp',
    'src/auto_aim/autoaim_common/solver/controller_product.hpp',
    'src/auto_aim/autoaim_common/detector/neural_product.hpp',
    'src/auto_aim/detector/armor_network.hpp',
    'src/auto_aim/autoaim_common/tracker/product.hpp',
    'src/auto_aim/autoaim_common/tracker/prediction.hpp',
    'src/auto_aim/autoaim_common/tracker/special_product.hpp',
    'src/auto_aim/autoaim_common/runtime/parallel_predictors.hpp',
    'src/auto_aim/autoaim_common/tracker/vehicle_product.hpp',
    'src/auto_aim/autoaim_common/solver/product.hpp',
]


def main():
    update_reference('assets/docs/reference/AUTO_AIM_API.md', HEADERS, 'Pure Nav · 自瞄 API 参考')


if __name__ == "__main__":
    main()
