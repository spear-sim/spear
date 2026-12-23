#
# Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
#

import json
import numpy as np
import spear


_sp_proxy_ids_proxy_component_manager_name = "__SP_PROXY_IDS_PROXY_COMPONENT_MANAGER__"

class SegmentationService(spear.Service):
    def __init__(self, entry_point_caller, sp_func_service, unreal_service, config):
        assert sp_func_service.is_top_level_service()
        assert unreal_service.is_top_level_service()

        super().__init__(
            entry_point_caller=entry_point_caller,
            sp_func_service=sp_func_service,
            unreal_service=unreal_service,
            config=config)

        self._proxy_component_manager = None
        self._reserved_id = None

    def initialize(self):
        proxy_component_managers = self.unreal_service.find_actors_by_class_as_dict(uclass="ASpProxyIdsComponentManager")
        if len(proxy_component_managers) == 0:
            spear.log("No proxy component manager detected, spawning...")
            self._proxy_component_manager = self.unreal_service.spawn_actor(uclass="ASpProxyIdsComponentManager", spawn_parameters={"ObjectFlags": ["RF_Transient"], "bHideFromSceneOutliner": True})
            self.unreal_service.try_set_stable_name_for_actor(actor=self._proxy_component_manager, stable_name=_sp_proxy_ids_proxy_component_manager_name)
            self._proxy_component_manager.Initialize()
            spear.log("Finished spawning.")
        elif len(proxy_component_managers) == 1:
            if _sp_proxy_ids_proxy_component_manager_name in proxy_component_managers.keys():
                spear.log("Proxy component manager detected, reinitializing...")
                self._proxy_component_manager = proxy_component_managers[_sp_proxy_ids_proxy_component_manager_name]
                self._proxy_component_manager.Terminate()
                self._proxy_component_manager.Initialize()
                spear.log("Finished reinitializing.")
            else:
                spear.log("Unexpected proxy component manager detected, giving up...")
                assert False
        else:
            spear.log("Multiple proxy component managers detected, giving up...")
            assert False

        # cache the reserved ID, which is never allocated and is used as the clear color (see ProxyMeshComponentManager::getReservedId())
        self._reserved_id = self._proxy_component_manager.GetReservedId()

    def terminate(self):
        self._reserved_id = None
        if self._proxy_component_manager is not None:
            self._proxy_component_manager.Terminate()
            self.unreal_service.destroy_actor(actor=self._proxy_component_manager)
            self._proxy_component_manager = None

    def get_segmentation_id_descs(self, include_debug_info=False, sp_proxy_id_descs=None, as_raw=None, as_global=None, as_visible=None):
        assert self._proxy_component_manager is not None

        if as_raw is not None:
            assert as_raw
            assert as_global is None
            assert as_visible is None
        elif as_global is not None:
            assert as_global
            assert as_visible is None
        elif as_visible is not None:
            assert as_visible
        else:
            as_global = True

        # get descs from the manager if the caller didn't provide them (we treat caller-provided descs as read-only)
        if sp_proxy_id_descs is not None:
            assert not include_debug_info
        else:
            spear.log("Getting segmentation ID descs...")
            sp_proxy_id_descs = self._proxy_component_manager.GetSpProxyIdDescs(bIncludeDebugInfo=include_debug_info)
            spear.log("Finished getting segmentation ID descs.")

        segmentation_id_descs = []
        for sp_proxy_id_desc in sp_proxy_id_descs:
            segmentation_id_desc = dict(sp_proxy_id_desc) # shallow copy to avoid mutating the input

            # convert pointer strings to handles
            segmentation_id_desc["Component"] = spear.to_handle(obj=sp_proxy_id_desc["Component"])
            segmentation_id_desc["Material"] = spear.to_handle(obj=sp_proxy_id_desc["Material"])
            segmentation_id_desc["Actor"] = spear.to_handle(obj=sp_proxy_id_desc["Actor"])

            # parse property JSON strings into dicts and relabel (the strings are "{}" if debug info wasn't requested)
            segmentation_id_desc["ComponentProperties"] = json.loads(segmentation_id_desc.pop("ComponentPropertiesString"))
            segmentation_id_desc["MaterialProperties"] = json.loads(segmentation_id_desc.pop("MaterialPropertiesString"))
            segmentation_id_desc["ActorProperties"] = json.loads(segmentation_id_desc.pop("ActorPropertiesString"))

            segmentation_id_descs.append(segmentation_id_desc)

        if as_raw:
            # as_raw: don't sort descs
            return segmentation_id_descs
        else:
            # as_global or as_visible: sort descs by ID
            segmentation_id_descs_sort_indices = np.argsort([ segmentation_id_desc["ProxyId"] for segmentation_id_desc in segmentation_id_descs ])
            segmentation_id_descs = [ segmentation_id_descs[i] for i in segmentation_id_descs_sort_indices ]
            return segmentation_id_descs

    def get_segmentation_data(self, sp_proxy_ids_bgra_uint8_image=None, sp_proxy_ids_rgba_float16_image=None, include_debug_info=False, segmentation_id_descs=None, as_raw=None, as_global=None, as_visible=None):
        assert self._proxy_component_manager is not None

        if sp_proxy_ids_bgra_uint8_image is not None:
            assert sp_proxy_ids_rgba_float16_image is None
        elif sp_proxy_ids_rgba_float16_image is not None:
            assert sp_proxy_ids_bgra_uint8_image is None
        else:
            assert False

        if as_raw is not None:
            assert as_raw
            assert as_global is None
            assert as_visible is None
        elif as_global is not None:
            assert as_global
            assert as_visible is None
        elif as_visible is not None:
            assert as_visible
        else:
            as_visible = True

        # decode raw segmentation image to raw IDs
        if sp_proxy_ids_bgra_uint8_image is not None:
            raw_id_image = spear.image.get_proxy_ids_bgra_uint8_as_uint32(proxy_ids_bgra_uint8=sp_proxy_ids_bgra_uint8_image)
        elif sp_proxy_ids_rgba_float16_image is not None:
            raw_id_image = spear.image.get_proxy_ids_rgba_float16_as_uint32(proxy_ids_rgba_float16=sp_proxy_ids_rgba_float16_image)
        else:
            assert False

        # get global descs or use caller-provided descs
        if segmentation_id_descs is not None:
            global_descs = segmentation_id_descs
        else:
            global_descs = self.get_segmentation_id_descs(include_debug_info=include_debug_info, as_raw=as_raw, as_global=as_global, as_visible=as_visible)

        global_raw_ids = np.array([ desc["ProxyId"] for desc in global_descs ])

        # get visible raw IDs in the image and their inverse mapping
        visible_raw_ids, visible_raw_ids_inverse = np.unique(raw_id_image, return_inverse=True)

        if not np.all(np.isin(visible_raw_ids, global_raw_ids)):
            visible_raw_ids_not_in_global_raw_ids = visible_raw_ids[np.logical_not(np.isin(visible_raw_ids, global_raw_ids))]
            spear.log("visible_raw_ids: ", visible_raw_ids)
            spear.log("global_raw_ids: ", global_raw_ids)
            spear.log("visible_raw_ids not in global_raw_ids: ", visible_raw_ids_not_in_global_raw_ids)
            spear.log("reserved_id: ", self._reserved_id)

            if self.config.SPEAR.SEGMENTATION_SERVICE.VISUAL_DEBUGGING:
                import cv2

                # Show both debug images in their own windows and wait for a keypress. cv2 displays BGRA uint8
                # images natively, but doesn't support float16 images, so we convert RGBA float16 images to BGRA
                # float32 images.
                if sp_proxy_ids_bgra_uint8_image is not None:
                    cv2.imshow("sp_proxy_ids_bgra_uint8_image", sp_proxy_ids_bgra_uint8_image)
                elif sp_proxy_ids_rgba_float16_image is not None:
                    cv2.imshow("sp_proxy_ids_rgba_float16_image", sp_proxy_ids_rgba_float16_image[:,:,[2,1,0,3]].astype(np.float32))
                else:
                    assert False

                cv2.imshow("visible_raw_ids_not_in_global_raw_ids", (np.isin(raw_id_image, visible_raw_ids_not_in_global_raw_ids) * 255).astype(np.uint8))

                cv2.waitKey(0)
                cv2.destroyAllWindows()

        # The reserved ID is never allocated, so any reserved ID pixel indicates a bug. It is used as the render
        # target's clear color (see USpSceneCaptureComponent2D::Initialize()), and for hair groups that have no proxy ID
        # (see SpProxyIdRenderer::overwriteSceneColorWithHairStrandProxyIds_RenderThread(...)). The reserved ID is never
        # in global_raw_ids, so the visual debugging block above shows reserved ID pixels.
        assert not np.any(raw_id_image == self._reserved_id)

        # verify all visible raw IDs are known to the manager
        assert np.all(np.isin(visible_raw_ids, global_raw_ids))

        if as_raw:
            return {"id_image": raw_id_image, "id_descs": global_descs}

        # as_global or as_visible: global descs must be sorted by ID for np.searchsorted(...) below, descs returned by
        # get_segmentation_id_descs(...) are already sorted, so we only need to check caller-provided descs
        if segmentation_id_descs is not None:
            assert np.all(global_raw_ids[:-1] <= global_raw_ids[1:])

        # map visible raw IDs to global array indices via searchsorted (both arrays are sorted)
        visible_global_ids = np.searchsorted(global_raw_ids, visible_raw_ids)

        # remap raw ID image to global ID image
        global_id_image = visible_global_ids[visible_raw_ids_inverse].reshape(raw_id_image.shape)

        if as_global:
            return {"id_image": global_id_image, "id_descs": global_descs}

        # ensure the background entry (global index 0) is always included
        if 0 not in visible_global_ids:
            visible_global_ids = np.concatenate(([0], visible_global_ids))

        # filter descs to only include visible raw IDs
        visible_descs = [ global_descs[i] for i in visible_global_ids ]

        # remap global ID image to visible ID image
        global_visible_ids = np.zeros(len(global_descs), dtype=np.int32)
        global_visible_ids[visible_global_ids] = np.arange(len(visible_global_ids))
        visible_id_image = global_visible_ids[global_id_image]

        return {"id_image": visible_id_image, "id_descs": visible_descs}

    #
    # Configuration options
    #

    def get_allowed_actors(self):
        assert self._proxy_component_manager is not None
        return self._proxy_component_manager.GetAllowedActors()

    def set_allowed_actors(self, allowed_actors):
        assert self._proxy_component_manager is not None
        self._proxy_component_manager.SetAllowedActors(AllowedActors=allowed_actors)

    def get_allowed_components(self):
        assert self._proxy_component_manager is not None
        return self._proxy_component_manager.GetAllowedComponents()

    def set_allowed_components(self, allowed_components):
        assert self._proxy_component_manager is not None
        self._proxy_component_manager.SetAllowedComponents(AllowedComponents=allowed_components)

    def get_ignored_actors(self):
        assert self._proxy_component_manager is not None
        return self._proxy_component_manager.GetIgnoredActors()

    def set_ignored_actors(self, ignored_actors):
        assert self._proxy_component_manager is not None
        self._proxy_component_manager.SetIgnoredActors(IgnoredActors=ignored_actors)

    def get_ignored_components(self):
        assert self._proxy_component_manager is not None
        return self._proxy_component_manager.GetIgnoredComponents()

    def set_ignored_components(self, ignored_components):
        assert self._proxy_component_manager is not None
        self._proxy_component_manager.SetIgnoredComponents(IgnoredComponents=ignored_components)

    def get_update_every_frame(self):
        assert self._proxy_component_manager is not None
        return self._proxy_component_manager.bUpdateProxyComponentsEveryTick.get()

    def set_update_every_frame(self, update_every_frame):
        assert self._proxy_component_manager is not None
        self._proxy_component_manager.bUpdateProxyComponentsEveryTick = update_every_frame

    def get_use_per_instance_ids(self):
        assert self._proxy_component_manager is not None
        return self._proxy_component_manager.GetUsePerInstanceIds()

    def set_use_per_instance_ids(self, use_per_instance_ids):
        assert self._proxy_component_manager is not None
        self._proxy_component_manager.SetUsePerInstanceIds(bInUsePerInstanceIds=use_per_instance_ids)

    #
    # Explicit update functions. The default behavior of SegmentationService is to automatically update its internal
    # segmentation book-keeping data structures every frame. These automatic updates handle actors and components being
    # spawned, destroyed, hidden, or shown, but they don't handle changes to the meshes, materials, or instances of
    # existing components. Moving and animating existing components doesn't require any updates. Automatic updates can
    # be expensive for large scenes, so a user can optionally call set_update_every_frame(update_every_frame=False) to
    # disable them, in which case the user must call update() whenever a segmentation-visible actor or component is
    # spawned, destroyed, hidden, or shown.
    #
    # A user can call rebuild() after changing the meshes, materials, or instances of existing components to recreate
    # all segmentation data from scratch. Note that segmentation IDs will be different after calling rebuild().
    #
    # By default, each instance in an instanced static mesh component gets its own segmentation ID, and the InstanceId
    # field in each segmentation ID desc stores the instance's index. A user can call set_use_per_instance_ids(use_per_instance_ids=False)
    # to make all instances share a segmentation ID, in which case InstanceId is -1. The user must call rebuild() after
    # calling set_use_per_instance_ids(...).
    #

    def update(self):
        assert self._proxy_component_manager is not None
        return self._proxy_component_manager.Update()

    def rebuild(self):
        assert self._proxy_component_manager is not None
        return self._proxy_component_manager.Rebuild()
