#
# Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
#

import argparse
import colorsys
import cv2
import numpy as np
import os
import spear


parser = argparse.ArgumentParser()
parser.add_argument("--teaser", action="store_true")
args = parser.parse_args()

if args.teaser:
    width = 1920
    height = 1080
else:
    width = None
    height = None


if __name__ == "__main__":

    # create instance
    instance = spear.Instance()
    game = instance.get_game()

    # initialize actors and components
    with instance.begin_frame():

        # spawn camera sensor and get the hit_proxy_ids component
        bp_camera_sensor_uclass = game.unreal_service.load_class(uclass="AActor", name="/SpContent/Blueprints/BP_CameraSensor.BP_CameraSensor_C")
        bp_camera_sensor = game.unreal_service.spawn_actor(uclass=bp_camera_sensor_uclass)
        hit_proxy_ids_component = game.unreal_service.get_component_by_name(actor=bp_camera_sensor, component_name="DefaultSceneRoot.hit_proxy_ids", uclass="USpSceneCaptureComponent2D")

        # configure the hit_proxy_ids component to match the viewport (width, height, FOV, etc)
        viewport_desc = game.viewport_service.get_current_viewport_desc()
        game.viewport_service.align_camera_with_viewport(camera_sensor=bp_camera_sensor, camera_components=hit_proxy_ids_component, viewport_desc=viewport_desc, widths=width, heights=height)

        # need to call initialize_sp_funcs() after calling Initialize() because read_pixels() is registered during Initialize()
        hit_proxy_ids_component.Initialize()
        hit_proxy_ids_component.initialize_sp_funcs()

    with instance.end_frame():
        pass

    # waits for the engine to be completely idle and advances a minimum of 4 frames, recommended after spawning a camera sensor
    game.async_loading_service.wait_for_engine_idle()

    # get rendered frame, hit proxy IDs are only valid until render state is recreated, so we get hit proxy descs in
    # the same frame that we read pixels
    with instance.begin_frame():
        pass
    with instance.end_frame():
        data_bundle = hit_proxy_ids_component.read_pixels()
        segmentation_data = game.hit_proxy_service.get_segmentation_data(hit_proxy_ids_bgra_uint8_image=data_bundle["arrays"]["data"])
        id_image = segmentation_data["id_image"]
        id_descs = segmentation_data["id_descs"]

    # log hit proxy descs
    spear.pprint(obj=id_descs)

    # generate random colors for hit proxy IDs, the background ID is 0 and is always black
    colors = np.zeros((len(id_descs), 3), dtype=np.uint8)
    for i in range(1, len(id_descs)):
        colors[i] = np.round(np.array(colorsys.hsv_to_rgb(np.random.uniform(), 0.8, 1.0))*255.0).astype(np.uint8)
    image = colors[id_image][:,:,[2,1,0]] # RGB -> BGR

    # show rendered frame now that we're outside of with instance.end_frame()
    cv2.imshow("hit_proxy_ids", image)
    cv2.waitKey(0)

    # save image
    image_file = spear.path.realpath(os.path.dirname(__file__), "image.png")
    spear.image.save_image(image=image, image_file=image_file)

    # terminate actors and components
    with instance.begin_frame():
        pass
    with instance.end_frame():
        hit_proxy_ids_component.terminate_sp_funcs()
        hit_proxy_ids_component.Terminate()
        game.unreal_service.destroy_actor(actor=bp_camera_sensor)

    spear.log("Done.")
