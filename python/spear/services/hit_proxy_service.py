#
# Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
#

import json
import numpy as np
import spear


# HitProxyService decodes images rendered by a USpSceneCaptureComponent2D with the HitProxies show flag enabled. Unlike
# SegmentationService, HitProxyService doesn't need to be initialized, because hit proxies are allocated by Unreal
# whenever render state is created in the editor. Hit proxy IDs are only valid until render state is recreated, so
# a user should get hit proxy descs and render hit proxy images in the same frame.
#
# Translucent primitives are included in hit proxy images according to the global "Allow Select Translucent" editor
# setting, which a user can set as follows:
#
#     editor.cdo.UEditorPerProjectUserSettings.bAllowSelectTranslucent = True
#
# Unreal always includes translucent primitives in orthographic hit proxy images, so USpSceneCaptureComponent2D
# requires this setting to be enabled for orthographic projections (see USpSceneCaptureComponent2D::Initialize()).

class HitProxyService(spear.Service):
    def __init__(self, entry_point_caller, sp_func_service, unreal_service, cdo, config):
        assert sp_func_service.is_top_level_service()
        assert unreal_service.is_top_level_service()

        super().__init__(
            entry_point_caller=entry_point_caller,
            sp_func_service=sp_func_service,
            unreal_service=unreal_service,
            cdo=cdo,
            config=config)

    def get_segmentation_id_descs(self, include_debug_info=False, hit_proxy_id_descs=None, as_raw=None, as_global=None, as_visible=None):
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

        # get descs from Unreal if the caller didn't provide them (we treat caller-provided descs as read-only)
        if hit_proxy_id_descs is not None:
            assert not include_debug_info
        else:
            spear.log("Getting segmentation ID descs...")
            hit_proxy_id_descs = self.cdo.USpHitProxy.GetHitProxyIdDescs(bIncludeDebugInfo=include_debug_info)
            spear.log("Finished getting segmentation ID descs.")

        segmentation_id_descs = []
        for hit_proxy_id_desc in hit_proxy_id_descs:
            segmentation_id_desc = dict(hit_proxy_id_desc) # shallow copy to avoid mutating the input

            # Unreal allocates hit proxy IDs starting at 0, and the background desc has an ID of -1 (i.e., INDEX_NONE),
            # so we add 1 to all IDs so the background desc has an ID of 0, which matches SegmentationService. We add 1
            # to the IDs in hit proxy images in the same way in get_segmentation_data(...).
            segmentation_id_desc["ProxyId"] = hit_proxy_id_desc["ProxyId"] + 1

            # convert pointer strings to handles
            segmentation_id_desc["Component"] = spear.to_handle(obj=hit_proxy_id_desc["Component"])
            segmentation_id_desc["Material"] = spear.to_handle(obj=hit_proxy_id_desc["Material"])
            segmentation_id_desc["Actor"] = spear.to_handle(obj=hit_proxy_id_desc["Actor"])

            # parse property JSON strings into dicts and relabel (the strings are "{}" if debug info wasn't requested)
            segmentation_id_desc["ComponentProperties"] = json.loads(segmentation_id_desc.pop("ComponentPropertiesString"))
            segmentation_id_desc["MaterialProperties"] = json.loads(segmentation_id_desc.pop("MaterialPropertiesString"))
            segmentation_id_desc["ActorProperties"] = json.loads(segmentation_id_desc.pop("ActorPropertiesString"))

            segmentation_id_descs.append(segmentation_id_desc)

        if as_raw:
            # as_raw: don't sort descs
            return segmentation_id_descs
        else:
            # as_global or as_visible: sort descs by ID, the background desc has an ID of 0 so it is always first
            segmentation_id_descs_sort_indices = np.argsort([ segmentation_id_desc["ProxyId"] for segmentation_id_desc in segmentation_id_descs ])
            segmentation_id_descs = [ segmentation_id_descs[i] for i in segmentation_id_descs_sort_indices ]
            return segmentation_id_descs

    def get_segmentation_data(self, hit_proxy_ids_bgra_uint8_image, include_debug_info=False, segmentation_id_descs=None, as_raw=None, as_global=None, as_visible=None):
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

        # Decode hit proxy IDs from all 4 channels (see FHitProxyId::FHitProxyId(FColor) in Engine/Source/Runtime/Engine/Private/HitProxies.cpp).
        # The hit proxy pass clears to white with an alpha of 1, which decodes to 0xFFFFFFFF (i.e., INDEX_NONE). We add
        # 1 to all IDs so background pixels have an ID of 0, which matches SegmentationService. We add 1 to the desc IDs
        # in the same way in get_segmentation_id_descs(...). Adding 1 to a uint32 array wraps around without any
        # warnings. Any pixel that doesn't decode to a known ID, e.g., from the render target's pink clear color,
        # indicates that the image was never rendered with the hit proxy pass.
        hit_proxy_id_image = hit_proxy_ids_bgra_uint8_image.view(np.int32).reshape(hit_proxy_ids_bgra_uint8_image.shape[:2])
        raw_id_image = hit_proxy_id_image.view(np.uint32) + np.uint32(1)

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

            if self.config.SPEAR.HIT_PROXY_SERVICE.VISUAL_DEBUGGING:
                import cv2

                # show both debug images in their own windows and wait for a keypress, cv2 displays BGRA uint8 images natively
                cv2.imshow("hit_proxy_ids_bgra_uint8_image", hit_proxy_ids_bgra_uint8_image)
                cv2.imshow("visible_raw_ids_not_in_global_raw_ids", (np.isin(raw_id_image, visible_raw_ids_not_in_global_raw_ids) * 255).astype(np.uint8))

                cv2.waitKey(0)
                cv2.destroyAllWindows()

        # Hit proxy IDs are indices into a TSparseArray, so they are never negative, and the only negative values that
        # the engine uses are INDEX_NONE (-1) and FHitProxyId::InvisibleHitProxyId (-2) (see Engine/Source/Runtime/Engine/Private/HitProxies.cpp).
        # Any other negative value indicates a bug, e.g., the render target's pink clear color has an alpha of 255, so it
        # decodes to a negative value (see USpSceneCaptureComponent2D::Initialize()). The visual debugging block above
        # shows these pixels, because they are never in global_raw_ids.
        assert np.all(hit_proxy_id_image >= -2)

        # verify all visible raw IDs are known to Unreal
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
