#
# Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
# Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
#

import os
import spear


# Each group of scripts only depends on content that is already checked in, or on assets created by scripts in previous groups.
script_groups = \
[
    #
    # SpCore content
    #

    [
        "create_asset_m_ppm_materials.py",
        "create_asset_m_ppm_visualizer_materials.py",
        "create_asset_m_sp_proxy_id_materials.py"
    ],
    [   # the scripts in this group must load the PPM_* materials created by create_asset_m_ppm_materials.py
        "create_asset_mi_ppm_ust_instances.py"
    ],

    #
    # SpContent content
    #

    [   # the scripts in this group must load SpCore content created by scripts in previous groups, e.g., the PPM_* materials
        # created by create_asset_m_ppm_materials.py and the MI_PPM_*_UST material instances created by create_asset_mi_ppm_ust_instances.py
        "create_asset_bp_axes.py",
        "create_asset_bp_camera_sensor.py",
        "create_asset_bp_camera_sensor_multi_view_13.py",
        "create_asset_bp_camera_sensor_multi_view_33.py",
        "create_asset_bp_camera_sensor_path_tracer.py",
        "create_asset_bp_camera_sensor_path_tracer_ust.py",
        "create_asset_bp_camera_sensor_ust.py",
        "create_asset_bp_sphere_agent.py",
        "create_asset_mppc_default_configs.py"
    ]
]


if __name__ == "__main__":

    for script_group in script_groups:
        for script in script_group:
            script_file = spear.path.realpath(os.path.dirname(__file__), script)
            spear.tools.run_python_script(script=script_file)

    spear.log("Done.")
