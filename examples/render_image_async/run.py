#
# Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
# Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
#

# Before running this file, rename user_config.yaml.example -> user_config.yaml and modify it with appropriate paths for your system.

import argparse
import cv2
import os
import spear
import time


parser = argparse.ArgumentParser()
parser.add_argument("--benchmark", action="store_true")
parser.add_argument("--double-buffered-readback", action="store_true")
parser.add_argument("--triple-buffered-readback", action="store_true")
parser.add_argument("--no-shared-memory", action="store_true")
parser.add_argument("--print-readback-spin-wait-info", action="store_true")
parser.add_argument("--standalone", action="store_true")
parser.add_argument("--standalone-with-extra-work", action="store_true")
args = parser.parse_args()

if args.benchmark:
    width = 1920
    height = 1080
else:
    width = None
    height = None


if __name__ == "__main__":

    assert args.double_buffered_readback + args.triple_buffered_readback <= 1
    assert args.standalone + args.standalone_with_extra_work <= 1
    shared_memory = not args.no_shared_memory
    buffered_readback = args.double_buffered_readback or args.triple_buffered_readback
    if args.triple_buffered_readback:
        num_priming_frames = 2
    elif args.double_buffered_readback:
        num_priming_frames = 1
    else:
        num_priming_frames = 0

    # create instance
    config = spear.get_config(user_config_files=[spear.path.realpath(os.path.dirname(__file__), "user_config.yaml")])
    spear.configure_system(config=config)
    instance = spear.Instance(config=config)
    game = instance.get_game()

    # initialize actors and components
    with instance.begin_frame():

        # force high-res textures for captured images
        game.console_service.set_cvar(name="r.Streaming.FramesForFullUpdate", value=0)
        game.console_service.set_cvar(name="r.Streaming.FullyLoadUsedTextures", value=1)

        # spawn camera sensor and get the final_tone_curve_hdr component
        bp_camera_sensor_uclass = game.unreal_service.load_class(uclass="AActor", name="/SpContent/Blueprints/BP_CameraSensor.BP_CameraSensor_C")
        bp_camera_sensor = game.unreal_service.spawn_actor(uclass=bp_camera_sensor_uclass)
        final_tone_curve_hdr_component = game.unreal_service.get_component_by_name(actor=bp_camera_sensor, component_name="DefaultSceneRoot.final_tone_curve_hdr", uclass="USpSceneCaptureComponent2D")

        # configure the final_tone_curve_hdr component to match the viewport (width, height, FOV, post-processing settings, etc)
        viewport_desc = game.viewport_service.get_current_viewport_desc()
        game.viewport_service.align_camera_with_viewport(camera_sensor=bp_camera_sensor, camera_components=final_tone_curve_hdr_component, viewport_desc=viewport_desc, widths=width, heights=height)

        if not shared_memory:
            final_tone_curve_hdr_component.bUseSharedMemory = False

        if args.double_buffered_readback:
            final_tone_curve_hdr_component.BufferingMode = "DoubleBuffered"
        elif args.triple_buffered_readback:
            final_tone_curve_hdr_component.BufferingMode = "TripleBuffered"

        if args.print_readback_spin_wait_info:
            final_tone_curve_hdr_component.bPrintReadbackSpinWaitInfo = True

        # update state for measuring "standalone" and "standalone + extra work" frame rates
        if args.standalone:
            final_tone_curve_hdr_component.bPrintFrameTimeEveryFrame = True
        elif args.standalone_with_extra_work:
            final_tone_curve_hdr_component.bPrintFrameTimeEveryFrame = True
            final_tone_curve_hdr_component.bReadPixelsEveryFrame = True

        # need to call initialize_sp_funcs() after calling Initialize() because read_pixels() is registered during Initialize()
        final_tone_curve_hdr_component.Initialize()
        final_tone_curve_hdr_component.initialize_sp_funcs()

    with instance.end_frame():
        pass # we could get rendered data here, but the rendered image will look better if we let temporal anti-aliasing etc accumulate additional information across frames

    # waits for the engine to be completely idle and advances a minimum of 4 frames, recommended after spawning a camera sensor
    game.async_loading_service.wait_for_engine_idle()

    # get rendered frame
    if buffered_readback:

        # priming frames
        for i in range(num_priming_frames):
            with instance.begin_frame():
                final_tone_curve_hdr_component.send_async.enqueue_read_pixels()
            with instance.end_frame():
                pass

        # steady state frame
        with instance.begin_frame():
            future_read_pixels = final_tone_curve_hdr_component.call_async.read_pixels()
            final_tone_curve_hdr_component.send_async.enqueue_read_pixels()
        with instance.end_frame():
            data_bundle = future_read_pixels.get()

    else:
        with instance.begin_frame():
            future = final_tone_curve_hdr_component.call_async.read_pixels()
        with instance.end_frame():
            data_bundle = future.get()

    # optional benchmarking
    if args.benchmark:

        # Before measuring "standalone" and "standalone + extra work" frame rates. When measuring "standalone"
        # performance, we turn our camera sensor off and render the scene to the viewport. When measuring "standalone +
        # extra work" performance, we turn the viewport off and render the scene to our camera sensor.

        if args.standalone:
            with instance.begin_frame():
                final_tone_curve_hdr_component.SetVisibility(bNewVisibility=False)
            with instance.end_frame():
                pass
        elif args.standalone_with_extra_work:
            with instance.begin_frame():
                game.viewport_service.set_viewport_rendering_enabled(enabled=False)
            with instance.end_frame():
                pass
        else:
            pass

        # sleep for a few seconds so we can benchmark "standalone" and "standalone + extra work" frame rates
        if args.standalone or args.standalone_with_extra_work:

            time.sleep(30.0)

            with instance.begin_frame():
                final_tone_curve_hdr_component.terminate_sp_funcs()
                final_tone_curve_hdr_component.Terminate()
                final_tone_curve_hdr_component.bPrintFrameTimeEveryFrame = False
                final_tone_curve_hdr_component.bReadPixelsEveryFrame = False
                final_tone_curve_hdr_component.Initialize()
                final_tone_curve_hdr_component.initialize_sp_funcs()
            with instance.end_frame():
                pass

        # After measuring "standalone" and "standalone + extra work" frame rates. We turn off the extra functionality
        # that we used for measuring, and we make sure the viewport is off for the remaining benchmarks, since all of
        # our images are rendered by our camera sensor.

        if args.standalone:
            with instance.begin_frame():
                game.viewport_service.set_viewport_rendering_enabled(enabled=False)
            with instance.end_frame():
                pass
        elif args.standalone_with_extra_work:
            pass # viewport rendering is already disabled
        else:
            with instance.begin_frame():
                game.viewport_service.set_viewport_rendering_enabled(enabled=False)
            with instance.end_frame():
                pass

        instance.step() # flush any async work that is still pending on the game thread

        # instance._client.client.get_timeout()
        num_steps = 100000
        start_time_seconds = time.time()
        for i in range(num_steps):
            instance._client.client.get_timeout()
        end_time_seconds = time.time()
        elapsed_time_seconds = end_time_seconds - start_time_seconds
        spear.log(f"Average time for instance._client.client.get_timeout(): {(elapsed_time_seconds / num_steps)*1000.0:.4f} ms ({num_steps / elapsed_time_seconds:.4f} FPS)")

        # instance.engine_globals_service.get_current_process_id()
        num_steps = 10000
        start_time_seconds = time.time()
        for i in range(num_steps):
            instance.engine_globals_service.get_current_process_id()
        end_time_seconds = time.time()
        elapsed_time_seconds = end_time_seconds - start_time_seconds
        spear.log(f"Average time for instance.engine_globals_service.get_current_process_id(): {(elapsed_time_seconds / num_steps)*1000.0:.4f} ms ({num_steps / elapsed_time_seconds:.4f} FPS)")

        # empty with instance.begin_frame() / with instance.end_frame()
        num_steps = 100
        start_time_seconds = time.time()
        for i in range(num_steps):
            with instance.begin_frame():
                pass
            with instance.end_frame():
                pass
        end_time_seconds = time.time()
        elapsed_time_seconds = end_time_seconds - start_time_seconds
        spear.log(f"Average frame time for empty with instance.begin_frame() / with instance.end_frame(): {(elapsed_time_seconds / num_steps)*1000.0:.4f} ms ({num_steps / elapsed_time_seconds:.4f} FPS)")

        # game.unreal_service.get_default_object(...)
        num_steps = 100
        start_time_seconds = time.time()
        for i in range(num_steps):
            with instance.begin_frame():
                pass
            with instance.end_frame():
                return_value = game.unreal_service.get_default_object(uclass="AActor", as_handle=True)
        end_time_seconds = time.time()
        elapsed_time_seconds = end_time_seconds - start_time_seconds
        spear.log(f"Average frame time for game.unreal_service.get_default_object(...): {(elapsed_time_seconds / num_steps)*1000.0:.4f} ms ({num_steps / elapsed_time_seconds:.4f} FPS)")

        # game.unreal_service.call_async.get_default_object(...)
        num_steps = 100
        start_time_seconds = time.time()
        for i in range(num_steps):
            with instance.begin_frame():
                future = game.unreal_service.call_async.get_default_object(uclass="AActor", as_handle=True)
            with instance.end_frame():
                return_value = future.get()
        end_time_seconds = time.time()
        elapsed_time_seconds = end_time_seconds - start_time_seconds
        spear.log(f"Average frame time for game.unreal_service.call_async.get_default_object(...): {(elapsed_time_seconds / num_steps)*1000.0:.4f} ms ({num_steps / elapsed_time_seconds:.4f} FPS)")

        # instance.sp_func_service.call_function(...)
        num_steps = 100
        if buffered_readback:
            for i in range(num_priming_frames):
                with instance.begin_frame():
                    final_tone_curve_hdr_component.enqueue_read_pixels()
                with instance.end_frame():
                    pass
        start_time_seconds = time.time()
        if buffered_readback:
            for i in range(num_steps):
                with instance.begin_frame():
                    data_bundle = final_tone_curve_hdr_component.read_pixels()
                    final_tone_curve_hdr_component.enqueue_read_pixels()
                with instance.end_frame():
                    pass
        else:
            for i in range(num_steps):
                with instance.begin_frame():
                    data_bundle = final_tone_curve_hdr_component.read_pixels()
                with instance.end_frame():
                    pass
        end_time_seconds = time.time()
        elapsed_time_seconds = end_time_seconds - start_time_seconds
        spear.log(f"Average frame time for instance.sp_func_service.call_function(...): {(elapsed_time_seconds / num_steps)*1000.0:.4f} ms ({num_steps / elapsed_time_seconds:.4f} FPS)")

        # instance.sp_func_service.call_function(...) (single-step)
        num_steps = 100
        if buffered_readback:
            for i in range(num_priming_frames):
                with instance.begin_frame():
                    final_tone_curve_hdr_component.enqueue_read_pixels()
                with instance.end_frame(single_step=True):
                    pass
        start_time_seconds = time.time()
        if buffered_readback:
            for i in range(num_steps):
                with instance.begin_frame():
                    data_bundle = final_tone_curve_hdr_component.read_pixels()
                    final_tone_curve_hdr_component.enqueue_read_pixels()
                with instance.end_frame(single_step=True):
                    pass
        else:
            for i in range(num_steps):
                with instance.begin_frame():
                    data_bundle = final_tone_curve_hdr_component.read_pixels()
                with instance.end_frame(single_step=True):
                    pass
        end_time_seconds = time.time()
        instance.step() # needed after the last call to instance.end_frame(single_step=True)
        elapsed_time_seconds = end_time_seconds - start_time_seconds
        spear.log(f"Average frame time for instance.sp_func_service.call_function(...) (single-step): {(elapsed_time_seconds / num_steps)*1000.0:.4f} ms ({num_steps / elapsed_time_seconds:.4f} FPS)")

        # instance.sp_func_service.call_async.call_function(...)
        num_steps = 100
        if buffered_readback:
            for i in range(num_priming_frames):
                with instance.begin_frame():
                    final_tone_curve_hdr_component.send_async.enqueue_read_pixels()
                with instance.end_frame():
                    pass
        start_time_seconds = time.time()
        if buffered_readback:
            for i in range(num_steps):
                with instance.begin_frame():
                    future_read_pixels = final_tone_curve_hdr_component.call_async.read_pixels()
                    final_tone_curve_hdr_component.send_async.enqueue_read_pixels()
                with instance.end_frame():
                    data_bundle = future_read_pixels.get()
        else:
            for i in range(num_steps):
                with instance.begin_frame():
                    future = final_tone_curve_hdr_component.call_async.read_pixels()
                with instance.end_frame():
                    data_bundle = future.get()
        end_time_seconds = time.time()
        elapsed_time_seconds = end_time_seconds - start_time_seconds
        spear.log(f"Average frame time for instance.sp_func_service.call_async.call_function(...): {(elapsed_time_seconds / num_steps)*1000.0:.4f} ms ({num_steps / elapsed_time_seconds:.4f} FPS)")

        # instance.sp_func_service.call_async.call_function(...) (single-step)
        num_steps = 100
        if buffered_readback:
            for i in range(num_priming_frames):
                with instance.begin_frame():
                    final_tone_curve_hdr_component.send_async.enqueue_read_pixels()
                with instance.end_frame(single_step=True):
                    pass
        start_time_seconds = time.time()
        if buffered_readback:
            for i in range(num_steps):
                with instance.begin_frame():
                    future_read_pixels = final_tone_curve_hdr_component.call_async.read_pixels()
                    final_tone_curve_hdr_component.send_async.enqueue_read_pixels()
                with instance.end_frame(single_step=True):
                    data_bundle = future_read_pixels.get()
        else:
            for i in range(num_steps):
                with instance.begin_frame():
                    future = final_tone_curve_hdr_component.call_async.read_pixels()
                with instance.end_frame(single_step=True):
                    data_bundle = future.get()
        end_time_seconds = time.time()
        instance.step() # needed to get out of single_step=True mode
        elapsed_time_seconds = end_time_seconds - start_time_seconds
        spear.log(f"Average frame time for instance.sp_func_service.call_async.call_function(...) (single-step): {(elapsed_time_seconds / num_steps)*1000.0:.4f} ms ({num_steps / elapsed_time_seconds:.4f} FPS)")

        # restore viewport rendering
        with instance.begin_frame():
            game.viewport_service.set_viewport_rendering_enabled(enabled=True)
        with instance.end_frame():
            pass

        # pause so the benchmark results above are easy to read before the UE application's shutdown output
        input("Press any key to continue...")

    # show debug data now that we're outside of instance.end_frame()
    spear.log('data_bundle["arrays"]["data"].flags["ALIGNED"]: ', data_bundle["arrays"]["data"].flags["ALIGNED"])

    # show rendered frame now that we're outside of with instance.end_frame()
    cv2.imshow("final_tone_curve_hdr", data_bundle["arrays"]["data"])
    cv2.waitKey(0)
    cv2.destroyAllWindows()

    # save image (cv2 writes the native BGR, dropping alpha)
    image_file = spear.path.realpath(os.path.dirname(__file__), "image.png")
    spear.image.save_image(image=data_bundle["arrays"]["data"][:,:,[0,1,2]], image_file=image_file)

    # terminate actors and components
    with instance.begin_frame():
        pass
    with instance.end_frame():
        final_tone_curve_hdr_component.terminate_sp_funcs()
        final_tone_curve_hdr_component.Terminate()
        game.unreal_service.destroy_actor(actor=bp_camera_sensor)

    if args.benchmark:
        instance.close()

    spear.log("Done.")
