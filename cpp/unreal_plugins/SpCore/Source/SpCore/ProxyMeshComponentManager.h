//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <stdint.h> // int32_t, uint32_t

#include <concepts> // std::same_as
#include <map>
#include <set>
#include <string>
#include <vector>

#include <Components/ActorComponent.h>
#include <Components/HierarchicalInstancedStaticMeshComponent.h>
#include <Components/InstancedStaticMeshComponent.h>
#include <Components/PrimitiveComponent.h>
#include <Components/SkeletalMeshComponent.h>
#include <Components/SplineMeshComponent.h>
#include <Components/StaticMeshComponent.h>
#include <Containers/Array.h>
#include <Engine/CollisionProfile.h>        // UCollisionProfile
#include <Engine/EngineBaseTypes.h>         // ELevelTick
#include <Engine/EngineTypes.h>             // ECollisionEnabled, EComponentMobility, FAttachmentTransformRules
#include <Engine/World.h>
#include <GameFramework/Actor.h>
#include <GroomAsset.h>
#include <GroomAssetRendering.h>            // FHairGroupsRendering
#include <GroomComponent.h>
#include <HairStrandsInterface.h>           // EHairGeometryType
#include <Materials/MaterialInstanceDynamic.h>
#include <Materials/MaterialInterface.h>
#include <Math/Color.h>
#include <Math/Transform.h>                 // FTransform
#include <Misc/CoreMiscDefines.h>           // INDEX_NONE
#include <RenderUtils.h>                    // NaniteSplineMeshesSupported
#include <UObject/NameTypes.h>              // FName
#include <UObject/ObjectMacros.h>           // RF_Transient
#include <UObject/ObjectPtr.h>              // TObjectPtr
#include <UObject/StrongObjectPtr.h>        // TStrongObjectPtr
#include <UObject/UObjectGlobals.h>         // LoadObject
#include <UObject/WeakObjectPtrTemplates.h> // TWeakObjectPtr

#include "SpCore/Assert.h"
#include "SpCore/Config.h"
#include "SpCore/Log.h"
#include "SpCore/ProxyComponentManager.h"
#include "SpCore/Std.h"
#include "SpCore/Unreal.h"
#include "SpCore/UnrealUtils.h"

class UPrimitiveComponent;
struct FActorComponentTickFunction;

struct ProxyMeshComponentData
{
    TWeakObjectPtr<UPrimitiveComponent> non_proxy_component_;
    TWeakObjectPtr<UPrimitiveComponent> proxy_component_; // could be a vector but we currently create at most one proxy component per non-proxy component
    std::set<uint32_t> proxy_ids_;

    // Only for mesh components that don't have proxy geometry, see ProxyMeshComponentManager::createProxyIds(...) for mesh components.
    std::vector<std::vector<uint32_t>> material_slot_colors_; // one color for each material slot and instance, or one color for each material slot if all instances share an ID

    // Only for grooms, see ProxyMeshComponentManager::createProxyIds(...) for UGroomComponent.
    std::vector<uint32_t> hair_group_colors_;
};

struct ProxyIdDesc
{
    uint32_t proxy_id_ = 0;
    int32_t instance_id_ = -1; // -1 for non-instanced components, or if per-instance IDs are disabled
    bool is_valid_ = false;
    bool has_proxy_geometry_ = false; // true if non_proxy_component_ has a proxy component, see ProxyMeshComponentManager::createProxyIds(...)
    TWeakObjectPtr<UPrimitiveComponent> non_proxy_component_;
    TWeakObjectPtr<UMaterialInterface> non_proxy_material_;
};

//
// ProxyMeshComponentManager inherits ProxyComponentManager<ProxyMeshComponentManager, ProxyMeshComponentData> (CRTP)
// and owns per-material-slot proxy geometry bookkeeping. Derived classes (e.g., ProxyIdsComponentManager) override the
// virtual methods to customize material creation.
//

class ProxyMeshComponentManager : public ProxyComponentManager<ProxyMeshComponentManager, ProxyMeshComponentData>
{
public:
    ProxyMeshComponentManager() = delete;
    ProxyMeshComponentManager(AActor* owner)
    {
        SP_ASSERT(owner);
        owner_ = owner;
    }

    virtual ~ProxyMeshComponentManager() = default;

protected:

    //
    // ProxyComponentManager<...> interface. Called from ProxyComponentManager<...>::initialize() and
    // ProxyComponentManager<...>::terminate().
    //

    void initializeImpl() override
    {
        SP_ASSERT(isInitialized());

        ProxyComponentManager::initializeImpl();

        SP_ASSERT(proxy_id_descs_.empty());
        SP_ASSERT(proxy_ids_.empty());
        SP_ASSERT(show_only_components_.empty());

        SP_ASSERT(proxy_id_initial_guess_ == 1);
        SP_ASSERT(use_per_instance_ids_);
        SP_ASSERT(allowed_actors_.empty());
        SP_ASSERT(allowed_components_.empty());
        SP_ASSERT(ignored_actors_.empty());
        SP_ASSERT(ignored_components_.empty());

        // Never allocate the reserved ID, so clear color pixels are never confused with rendered geometry.
        Std::insert(proxy_ids_, getReservedId());
    }

    void terminateImpl() override
    {
        SP_ASSERT(isInitialized());

        SP_ASSERT(proxy_id_descs_.empty());
        SP_ASSERT(proxy_ids_ == std::set<uint32_t>({getReservedId()}));
        SP_ASSERT(show_only_components_.empty());
        proxy_ids_.clear();

        proxy_id_initial_guess_ = 1;
        use_per_instance_ids_ = true;
        allowed_actors_.clear();
        allowed_components_.clear();
        ignored_actors_.clear();
        ignored_components_.clear();

        ProxyComponentManager::terminateImpl();
    }

public:

    //
    // Called from ASpProxyMeshComponentManager, e.g., when returning proxy geometry descs, allow lists, and ignore lists
    // to Python.
    //

    const std::map<uint32_t, ProxyIdDesc>& getProxyIdDescs() const { SP_ASSERT(isInitialized()); return proxy_id_descs_; }

    // Returns the non-proxy components that don't have proxy geometry, keyed by non-proxy component ID, i.e., grooms
    // and non-Nanite mesh components, which scene captures render with their own materials, see createProxyIds(...).
    const std::map<uint32_t, ProxyMeshComponentData>& getShowOnlyComponents() const { SP_ASSERT(isInitialized()); return show_only_components_; }

    std::vector<AActor*> getAllowedActors() const
    {
        SP_ASSERT(isInitialized());
        std::vector<AActor*> allowed_actors = Unreal::toPtr(allowed_actors_);
        SP_ASSERT(Unreal::isValid(allowed_actors));
        return allowed_actors;
    }

    void setAllowedActors(const std::vector<AActor*>& allowed_actors)
    {
        SP_ASSERT(isInitialized());
        SP_ASSERT(Unreal::isValid(allowed_actors));
        allowed_actors_ = Std::toVector<TWeakObjectPtr<AActor>>(allowed_actors);
    }

    std::vector<UPrimitiveComponent*> getAllowedComponents() const
    {
        SP_ASSERT(isInitialized());
        std::vector<UPrimitiveComponent*> allowed_components = Unreal::toPtr(allowed_components_);
        SP_ASSERT(Unreal::isValid(allowed_components));
        return allowed_components;
    }

    void setAllowedComponents(const std::vector<UPrimitiveComponent*>& allowed_components)
    {
        SP_ASSERT(isInitialized());
        SP_ASSERT(Unreal::isValid(allowed_components));
        allowed_components_ = Std::toVector<TWeakObjectPtr<UPrimitiveComponent>>(allowed_components);
    }

    std::vector<AActor*> getIgnoredActors() const
    {
        SP_ASSERT(isInitialized());
        std::vector<AActor*> ignored_actors = Unreal::toPtr(ignored_actors_);
        SP_ASSERT(Unreal::isValid(ignored_actors));
        return ignored_actors;
    }

    void setIgnoredActors(const std::vector<AActor*>& ignored_actors)
    {
        SP_ASSERT(isInitialized());
        SP_ASSERT(Unreal::isValid(ignored_actors));
        ignored_actors_ = Std::toVector<TWeakObjectPtr<AActor>>(ignored_actors);
    }

    std::vector<UPrimitiveComponent*> getIgnoredComponents() const
    {
        SP_ASSERT(isInitialized());
        std::vector<UPrimitiveComponent*> ignored_components = Unreal::toPtr(ignored_components_);
        SP_ASSERT(Unreal::isValid(ignored_components));
        return ignored_components;
    }

    void setIgnoredComponents(const std::vector<UPrimitiveComponent*>& ignored_components)
    {
        SP_ASSERT(isInitialized());
        SP_ASSERT(Unreal::isValid(ignored_components));
        ignored_components_ = Std::toVector<TWeakObjectPtr<UPrimitiveComponent>>(ignored_components);
    }

    // If use_per_instance_ids_ is true, then each instance in an instanced static mesh component gets its own ID for
    // each material slot. Otherwise, all instances share one ID for each material slot. Changes only affect proxy
    // components that are created after the change, so users need to rebuild the proxy components after changing this
    // flag.
    bool getUsePerInstanceIds() const { SP_ASSERT(isInitialized()); return use_per_instance_ids_; }
    void setUsePerInstanceIds(bool value) { SP_ASSERT(isInitialized()); use_per_instance_ids_ = value; }

    //
    // ProxyComponentManager<...> CRTP interface. These functions are called from ProxyComponentManager<...>.
    //

    // Calls func for each non-proxy component type that gets proxy components, so func must be a templated lambda that
    // takes the type as a template parameter. To support a new non-proxy component type, add it here.
    template <typename TFunc>
    static void forEachNonProxyComponentType(const TFunc& func)
    {
        func.template operator()<UStaticMeshComponent>();
        func.template operator()<USplineMeshComponent>();
        func.template operator()<USkeletalMeshComponent>();
        func.template operator()<UInstancedStaticMeshComponent>();
        func.template operator()<UHierarchicalInstancedStaticMeshComponent>();
        func.template operator()<UGroomComponent>();
    }

    template <typename TMeshComponent> requires
        std::same_as<TMeshComponent, UStaticMeshComponent>                      ||
        std::same_as<TMeshComponent, USplineMeshComponent>                      ||
        std::same_as<TMeshComponent, USkeletalMeshComponent>                    ||
        std::same_as<TMeshComponent, UInstancedStaticMeshComponent>             ||
        std::same_as<TMeshComponent, UHierarchicalInstancedStaticMeshComponent> ||
        std::same_as<TMeshComponent, UGroomComponent>
    bool shouldCreateProxyIdsForComponent(TMeshComponent* non_proxy_component) const
    {
        SP_ASSERT(isInitialized());
        SP_ASSERT(non_proxy_component->GetClass() == TMeshComponent::StaticClass());
        return isVisible(non_proxy_component) && isAllowed(non_proxy_component);
    }

    template <typename TMeshComponent> requires
        std::same_as<TMeshComponent, UStaticMeshComponent>                      ||
        std::same_as<TMeshComponent, USplineMeshComponent>                      ||
        std::same_as<TMeshComponent, USkeletalMeshComponent>                    ||
        std::same_as<TMeshComponent, UInstancedStaticMeshComponent>             ||
        std::same_as<TMeshComponent, UHierarchicalInstancedStaticMeshComponent> ||
        std::same_as<TMeshComponent, UGroomComponent>
    bool shouldDestroyProxyIdsForComponent(TMeshComponent* non_proxy_component) const
    {
        SP_ASSERT(isInitialized());
        SP_ASSERT(non_proxy_component->GetClass() == TMeshComponent::StaticClass());
        return !shouldCreateProxyIdsForComponent(non_proxy_component);
    }

    // Non-Nanite mesh components don't get proxy geometry, because USpSceneCaptureComponent2D renders them and
    // overwrites their pixels with proxy IDs using their own materials, so pixels that their materials discard, and
    // vertices that their materials move, are handled exactly like the renderer handles them, see SpProxyIdRenderer::overwriteSceneColorWithShowOnlyMeshProxyIds_RenderThread(...)
    // in SpProxyIdRenderer.cpp. So we only allocate and register IDs, choose the color that each material slot (and
    // instance) is drawn with, and add the component to show_only_components_. Our renderer doesn't support Nanite, so
    // Nanite mesh components get a proxy component of the same type, attached to the non-proxy component, which renders
    // the same geometry with materials that encode its proxy IDs. The parts that depend on the component type are
    // implemented in shouldCreateProxyGeometry(...), createShowOnlyMeshData(...), copyComponentState(...), createProxyComponentMaterials(...),
    // and markProxyComponentDirty(...).
    template <typename TMeshComponent> requires
        std::same_as<TMeshComponent, UStaticMeshComponent>          ||
        std::same_as<TMeshComponent, USplineMeshComponent>          ||
        std::same_as<TMeshComponent, USkeletalMeshComponent>        ||
        std::same_as<TMeshComponent, UInstancedStaticMeshComponent> ||
        std::same_as<TMeshComponent, UHierarchicalInstancedStaticMeshComponent>
    ProxyMeshComponentData createProxyIds(uint32_t non_proxy_component_id, TMeshComponent* non_proxy_component)
    {
        SP_ASSERT(isInitialized());

        ProxyMeshComponentData proxy_mesh_component_data;
        proxy_mesh_component_data.non_proxy_component_ = non_proxy_component;

        if (!shouldCreateProxyGeometry(non_proxy_component)) {
            createShowOnlyMeshData(&proxy_mesh_component_data, non_proxy_component);
            Std::insert(show_only_components_, non_proxy_component_id, proxy_mesh_component_data);
            return proxy_mesh_component_data;
        }

        std::string proxy_component_name = getProxyComponentLongNamePrefix(non_proxy_component);
        TMeshComponent* proxy_component = UnrealUtils::createSceneComponentOutsideOwnerConstructor<TMeshComponent>(getOwner(), non_proxy_component, proxy_component_name, RF_Transient);
        SP_ASSERT(proxy_component);

        proxy_mesh_component_data.proxy_component_ = proxy_component;

        bool new_visibility;
        bool propagate_to_children;

        // set visibility to false while configuring our proxy component
        new_visibility = false;
        propagate_to_children = true;
        proxy_component->SetVisibility(new_visibility, propagate_to_children);

        // Some component types (e.g., USplineMeshComponent) default to static mobility, and Unreal refuses to attach a
        // static component to a movable parent, so the attachment requested by createSceneComponentOutsideOwnerConstructor(...)
        // silently fails for these types. Proxy components must follow their non-proxy components, so we make them
        // movable and attach them explicitly.
        proxy_component->SetMobility(EComponentMobility::Movable);
        proxy_component->AttachToComponent(non_proxy_component, FAttachmentTransformRules::SnapToTargetIncludingScale);

        // configure component
        copyComponentState(proxy_component, non_proxy_component);

        if (shouldProxyComponentBeHiddenInViewport(non_proxy_component)) {
            proxy_component->SetVisibleInSceneCaptureOnly(true);
            proxy_component->bCastDynamicShadow = false;
            proxy_component->bCastStaticShadow = false;
            proxy_component->bAffectDistanceFieldLighting = false;
            proxy_component->bAffectDynamicIndirectLighting = false;
        }

        proxy_component->SetCanEverAffectNavigation(false);
        proxy_component->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        proxy_component->SetCollisionProfileName(UCollisionProfile::NoCollision_ProfileName); // needed in editor worlds
        proxy_component->SetGenerateOverlapEvents(false);

        createProxyComponentMaterials(&proxy_mesh_component_data, proxy_component, non_proxy_component);

        // mark as dirty
        markProxyComponentDirty(proxy_component);

        // tick
        float delta_time = 0.0f;
        ELevelTick level_tick = ELevelTick::LEVELTICK_All;
        FActorComponentTickFunction* this_tick_function = nullptr;
        proxy_component->TickComponent(delta_time, level_tick, this_tick_function);

        // set visibility back to true now that we're finished configuring
        new_visibility = true;
        propagate_to_children = true;
        proxy_component->SetVisibility(new_visibility, propagate_to_children);

        return proxy_mesh_component_data;
    }

    // Grooms don't get proxy geometry, because USpSceneCaptureComponent2D renders them and overwrites their pixels with
    // proxy IDs, see SpProxyIdRenderer::overwriteSceneColorWithHairStrandProxyIds_RenderThread(...) and SpProxyIdRenderer::overwriteSceneColorWithHairCardAndMeshProxyIds_RenderThread(...)
    // in SpProxyIdRenderer.cpp. So we only allocate a contiguous block of IDs, where hair group i has ID initial_id +
    // i, register the material that each hair group renders its strands with, choose the color that each hair group is
    // drawn with, and add the groom to show_only_components_.
    template <typename TGroomComponent> requires
        std::same_as<TGroomComponent, UGroomComponent>
    ProxyMeshComponentData createProxyIds(uint32_t non_proxy_component_id, TGroomComponent* non_proxy_component)
    {
        SP_ASSERT(isInitialized());

        ProxyMeshComponentData proxy_mesh_component_data;
        proxy_mesh_component_data.non_proxy_component_ = non_proxy_component;

        UGroomAsset* groom_asset = non_proxy_component->GroomAsset.Get();
        int32_t num_hair_groups = 0;
        if (groom_asset) {
            num_hair_groups = groom_asset->GetNumHairGroups();
            SP_ASSERT(groom_asset->GetHairGroupsRendering().Num() == num_hair_groups);
        }

        if (num_hair_groups > 0) {
            uint32_t initial_proxy_id = allocateProxyIds(num_hair_groups);
            if (Config::get<bool>("SP_CORE.PROXY_MESH_COMPONENT_MANAGER.VERBOSE")) {
                SP_LOG("Registering proxy IDs for non-proxy component: ", UnrealUtils::getStableName(non_proxy_component, true), " (hair groups = ", num_hair_groups, ", proxy IDs = ", initial_proxy_id, "-", initial_proxy_id + num_hair_groups - 1, ")");
            }

            for (int32_t i = 0; i < num_hair_groups; i++) {
                // See UGroomComponent::GetMaterialGeometryType(...) and GetMaterialIndexWithFallback(...) in
                // Engine/Plugins/Runtime/HairStrands/Source/HairStrandsCore/Private/GroomComponent.cpp.
                int32_t material_slot_index = groom_asset->GetMaterialIndex(groom_asset->GetHairGroupsRendering()[i].MaterialSlotName);
                if (material_slot_index == INDEX_NONE) {
                    material_slot_index = 0;
                }
                bool use_default_if_incompatible = true;
                UMaterialInterface* material = non_proxy_component->GetMaterial(material_slot_index, EHairGeometryType::Strands, use_default_if_incompatible);

                registerProxyIdDescImpl(&proxy_mesh_component_data, initial_proxy_id + i, -1, non_proxy_component, material);
                proxy_mesh_component_data.hair_group_colors_.push_back(createColorForProxyId(initial_proxy_id + i));
            }
        }

        Std::insert(show_only_components_, non_proxy_component_id, proxy_mesh_component_data);

        return proxy_mesh_component_data;
    }

    template <typename TMeshComponent> requires
        std::same_as<TMeshComponent, UStaticMeshComponent>          ||
        std::same_as<TMeshComponent, USplineMeshComponent>          ||
        std::same_as<TMeshComponent, USkeletalMeshComponent>        ||
        std::same_as<TMeshComponent, UInstancedStaticMeshComponent> ||
        std::same_as<TMeshComponent, UHierarchicalInstancedStaticMeshComponent>
    void destroyProxyIds(uint32_t non_proxy_component_id, ProxyMeshComponentData* proxy_mesh_component_data)
    {
        SP_ASSERT(isInitialized());
        if (Std::containsKey(show_only_components_, non_proxy_component_id)) {
            Std::remove(show_only_components_, non_proxy_component_id);
        }
        destroyProxyIdsImpl(proxy_mesh_component_data);
    }

    template <typename TGroomComponent> requires
        std::same_as<TGroomComponent, UGroomComponent>
    void destroyProxyIds(uint32_t non_proxy_component_id, ProxyMeshComponentData* proxy_mesh_component_data)
    {
        SP_ASSERT(isInitialized());
        Std::remove(show_only_components_, non_proxy_component_id);
        destroyProxyIdsImpl(proxy_mesh_component_data);
    }

    void flushProxyIds(ProxyMeshComponentData* proxy_mesh_component_data)
    {
        SP_ASSERT(isInitialized());
        SP_ASSERT(proxy_mesh_component_data);

        for (auto proxy_id : proxy_mesh_component_data->proxy_ids_) {
            if (Config::get<bool>("SP_CORE.PROXY_MESH_COMPONENT_MANAGER.VERBOSE")) {
                SP_LOG("Unregistering proxy geometry (proxy ID = ", proxy_id, ")");
            }
            unregisterProxyIdDescImpl(proxy_id);
        }
    }

private:

    //
    // Called from createProxyIds(...) to decide whether a mesh component gets proxy geometry, and to handle mesh
    // components that don't. Each function is overloaded on the non-proxy component type.
    //

    // Our renderer doesn't support Nanite, see shouldCompileOverwriteSceneColorWithShowOnlyMeshProxyIdsShader(...) in SpProxyIdRenderer.cpp.
    // Nanite meshes aren't drawn by mesh draw commands. Instead, they're rasterized into a visibility buffer that
    // encodes cluster and triangle indices per pixel, and the renderer's own hit proxy pass reads this buffer (see Nanite::DrawHitProxies(...)
    // in Engine/Source/Runtime/Renderer/Private/Nanite/NaniteEditor.cpp). But the visibility buffer is a transient RDG
    // texture that is only stored in a local variable in FDeferredShadingSceneRenderer::Render(...), and the Nanite
    // rasterizer isn't exported from the Renderer module, so we can't access the visibility buffer or rasterize our own
    // without modifying the engine. So we fall back to proxy geometry for Nanite meshes.
    template <typename TNonProxyComponent> requires
        std::same_as<TNonProxyComponent, UStaticMeshComponent>          ||
        std::same_as<TNonProxyComponent, UInstancedStaticMeshComponent> ||
        std::same_as<TNonProxyComponent, UHierarchicalInstancedStaticMeshComponent>
    static bool shouldCreateProxyGeometry(TNonProxyComponent* non_proxy_component)
    {
        return shouldCreateNaniteProxy(non_proxy_component) || hasShouldCreateProxyGeometryTag(non_proxy_component);
    }

    // Spline mesh components only render with Nanite if r.Nanite.AllowSplineMeshes and r.SplineMesh.RenderNanite are
    // both set, even if UStaticMeshComponent::ShouldCreateNaniteProxy(...) returns true, see USplineMeshComponent::CreateStaticMeshSceneProxy(...)
    // in Engine/Source/Runtime/Engine/Private/Components/SplineMeshComponent.cpp.
    template <typename TNonProxyComponent> requires
        std::same_as<TNonProxyComponent, USplineMeshComponent>
    static bool shouldCreateProxyGeometry(TNonProxyComponent* non_proxy_component)
    {
        bool render_nanite_spline_meshes = NaniteSplineMeshesSupported() && Unreal::getConsoleVariableValueAsBool("r.SplineMesh.RenderNanite");
        return
            (shouldCreateNaniteProxy(non_proxy_component) && render_nanite_spline_meshes) ||
            hasShouldCreateProxyGeometryTag(non_proxy_component);
    }

    template <typename TNonProxyComponent> requires
        std::same_as<TNonProxyComponent, USkeletalMeshComponent>
    static bool shouldCreateProxyGeometry(TNonProxyComponent* non_proxy_component)
    {
        return
            non_proxy_component->ShouldNaniteSkin() ||
            hasShouldCreateProxyGeometryTag(non_proxy_component);
    }

    static bool shouldCreateNaniteProxy(UStaticMeshComponent* non_proxy_component)
    {
        // UStaticMeshComponent::ShouldCreateNaniteProxy(...) is protected. We can't call the public
        // FStaticMeshSceneProxyDesc::ShouldCreateNaniteProxy(...) instead, because constructing an FStaticMeshSceneProxyDesc
        // dereferences the component's FSceneInterface, which is null if the component isn't registered.
        Nanite::FMaterialAudit* nanite_materials = nullptr;
        return SP_PROTECTED_MEMBER_FUNCTION(UStaticMeshComponent, ShouldCreateNaniteProxy)(non_proxy_component, nanite_materials);
    }

    static bool hasShouldCreateProxyGeometryTag(const UActorComponent* non_proxy_component)
    {
        const FName tag = "__SP_SHOULD_CREATE_PROXY_GEOMETRY__";
        const AActor* owner = non_proxy_component->GetOwner();
        return non_proxy_component->ComponentHasTag(tag) || (owner && owner->ActorHasTag(tag));
    }

    // Allocates one ID for each material slot, registers it, and chooses the color that it's drawn with.
    template <typename TNonProxyComponent> requires
        std::same_as<TNonProxyComponent, UStaticMeshComponent> ||
        std::same_as<TNonProxyComponent, USplineMeshComponent> ||
        std::same_as<TNonProxyComponent, USkeletalMeshComponent>
    void createShowOnlyMeshData(ProxyMeshComponentData* proxy_mesh_component_data, TNonProxyComponent* non_proxy_component)
    {
        for (int32_t i = 0; i < non_proxy_component->GetNumMaterials(); i++) {
            uint32_t proxy_id = allocateProxyIds(1);
            if (Config::get<bool>("SP_CORE.PROXY_MESH_COMPONENT_MANAGER.VERBOSE")) {
                SP_LOG("Registering proxy IDs for non-proxy component: ", UnrealUtils::getStableName(non_proxy_component, true), " (material slot = ", i, ", proxy ID = ", proxy_id, ")");
            }
            registerProxyIdDescImpl(proxy_mesh_component_data, proxy_id, -1, non_proxy_component, non_proxy_component->GetMaterial(i));
            proxy_mesh_component_data->material_slot_colors_.push_back({createColorForProxyId(proxy_id)});
        }
    }

    // If we're using per-instance IDs, then we allocate a contiguous block of IDs for each material slot, where instance
    // i has ID initial_id + i, and choose the color that each instance is drawn with. If there are no instances, then
    // there is nothing to render, so we fall back to allocating one ID for each material slot, see
    // createProxyComponentMaterials(...).
    template <typename TNonProxyComponent> requires
        std::same_as<TNonProxyComponent, UInstancedStaticMeshComponent> ||
        std::same_as<TNonProxyComponent, UHierarchicalInstancedStaticMeshComponent>
    void createShowOnlyMeshData(ProxyMeshComponentData* proxy_mesh_component_data, TNonProxyComponent* non_proxy_component)
    {
        int32_t num_instances = non_proxy_component->GetInstanceCount();
        bool use_per_instance_ids = use_per_instance_ids_ && num_instances > 0;

        for (int32_t i = 0; i < non_proxy_component->GetNumMaterials(); i++) {
            std::vector<uint32_t> colors;
            if (use_per_instance_ids) {
                uint32_t initial_proxy_id = allocateProxyIds(num_instances);
                if (Config::get<bool>("SP_CORE.PROXY_MESH_COMPONENT_MANAGER.VERBOSE")) {
                    SP_LOG("Registering proxy IDs for non-proxy component: ", UnrealUtils::getStableName(non_proxy_component, true), " (material slot = ", i, ", proxy IDs = ", initial_proxy_id, "-", initial_proxy_id + num_instances - 1, ")");
                }
                for (int32_t j = 0; j < num_instances; j++) {
                    uint32_t proxy_id = initial_proxy_id + j;
                    registerProxyIdDescImpl(proxy_mesh_component_data, proxy_id, j, non_proxy_component, non_proxy_component->GetMaterial(i));
                    colors.push_back(createColorForProxyId(proxy_id));
                }
            } else {
                uint32_t proxy_id = allocateProxyIds(1);
                if (Config::get<bool>("SP_CORE.PROXY_MESH_COMPONENT_MANAGER.VERBOSE")) {
                    SP_LOG("Registering proxy IDs for non-proxy component: ", UnrealUtils::getStableName(non_proxy_component, true), " (material slot = ", i, ", proxy ID = ", proxy_id, ")");
                }
                registerProxyIdDescImpl(proxy_mesh_component_data, proxy_id, -1, non_proxy_component, non_proxy_component->GetMaterial(i));
                colors.push_back(createColorForProxyId(proxy_id));
            }
            proxy_mesh_component_data->material_slot_colors_.push_back(std::move(colors));
        }
    }

    //
    // Called from createProxyIds(...) for mesh components that get proxy components. Each function is overloaded
    // on the proxy and non-proxy component types, so supporting a new mesh component type only requires overloading
    // the functions whose default behavior isn't appropriate for that type.
    //

    // Copies the state that determines the geometry of the non-proxy component.
    template <typename TProxyComponent, typename TNonProxyComponent> requires
        std::same_as<TProxyComponent, UStaticMeshComponent> && std::same_as<TNonProxyComponent, UStaticMeshComponent>
    static void copyComponentState(TProxyComponent* proxy_component, TNonProxyComponent* non_proxy_component)
    {
        proxy_component->SetStaticMesh(non_proxy_component->GetStaticMesh());
    }

    // Spline mesh components deform their mesh along a spline segment, so we also copy the spline segment and the
    // parameters that control how the mesh is deformed along it. Our proxy component's render state is recreated after
    // this function returns, which applies the new state, so we don't update the mesh here, which would also
    // unnecessarily rebuild collision.
    template <typename TProxyComponent, typename TNonProxyComponent> requires
        std::same_as<TProxyComponent, USplineMeshComponent> && std::same_as<TNonProxyComponent, USplineMeshComponent>
    static void copyComponentState(TProxyComponent* proxy_component, TNonProxyComponent* non_proxy_component)
    {
        proxy_component->SetStaticMesh(non_proxy_component->GetStaticMesh());
        proxy_component->SplineParams = non_proxy_component->SplineParams;
        proxy_component->bSmoothInterpRollScale = non_proxy_component->bSmoothInterpRollScale;

        bool update_mesh = false;
        proxy_component->SetForwardAxis(non_proxy_component->GetForwardAxis(), update_mesh);
        proxy_component->SetSplineUpDir(non_proxy_component->GetSplineUpDir(), update_mesh);
        proxy_component->SetBoundaryMin(non_proxy_component->GetBoundaryMin(), update_mesh);
        proxy_component->SetBoundaryMax(non_proxy_component->GetBoundaryMax(), update_mesh);
    }

    // Skeletal mesh components follow the non-proxy component's pose.
    template <typename TProxyComponent, typename TNonProxyComponent> requires
        std::same_as<TProxyComponent, USkeletalMeshComponent> && std::same_as<TNonProxyComponent, USkeletalMeshComponent>
    static void copyComponentState(TProxyComponent* proxy_component, TNonProxyComponent* non_proxy_component)
    {
        proxy_component->SetSkeletalMesh(non_proxy_component->GetSkeletalMeshAsset());
        proxy_component->SetLeaderPoseComponent(non_proxy_component);
    }

    // Instanced static mesh components also copy their instances.
    template <typename TProxyComponent, typename TNonProxyComponent> requires
        (std::same_as<TProxyComponent, UInstancedStaticMeshComponent>             && std::same_as<TNonProxyComponent, UInstancedStaticMeshComponent>) ||
        (std::same_as<TProxyComponent, UHierarchicalInstancedStaticMeshComponent> && std::same_as<TNonProxyComponent, UHierarchicalInstancedStaticMeshComponent>)
    static void copyComponentState(TProxyComponent* proxy_component, TNonProxyComponent* non_proxy_component)
    {
        proxy_component->SetStaticMesh(non_proxy_component->GetStaticMesh());
        proxy_component->SetCullDistances(non_proxy_component->InstanceStartCullDistance, non_proxy_component->InstanceEndCullDistance);

        int32_t num_instances = non_proxy_component->GetInstanceCount();

        // copy instance transforms in local space, because our proxy component is attached to the non-proxy component
        TArray<FTransform> instance_transforms;
        for (int32_t i = 0; i < num_instances; i++) {
            FTransform instance_transform;
            bool world_space = false;
            bool success = non_proxy_component->GetInstanceTransform(i, instance_transform, world_space);
            SP_ASSERT(success);
            instance_transforms.Add(instance_transform);
        }

        bool should_return_indices = false;
        bool world_space = false;
        proxy_component->AddInstances(instance_transforms, should_return_indices, world_space);
        SP_ASSERT(proxy_component->GetInstanceCount() == num_instances);
    }

    // Allocates one ID for each material slot, registers it, and assigns a material that renders it.
    template <typename TProxyComponent, typename TNonProxyComponent> requires
        (std::same_as<TProxyComponent, UStaticMeshComponent>   && std::same_as<TNonProxyComponent, UStaticMeshComponent>) ||
        (std::same_as<TProxyComponent, USplineMeshComponent>   && std::same_as<TNonProxyComponent, USplineMeshComponent>) ||
        (std::same_as<TProxyComponent, USkeletalMeshComponent> && std::same_as<TNonProxyComponent, USkeletalMeshComponent>)
    void createProxyComponentMaterials(ProxyMeshComponentData* proxy_mesh_component_data, TProxyComponent* proxy_component, TNonProxyComponent* non_proxy_component)
    {
        for (int32_t i = 0; i < non_proxy_component->GetNumMaterials(); i++) {
            uint32_t proxy_id = allocateProxyIds(1);
            if (Config::get<bool>("SP_CORE.PROXY_MESH_COMPONENT_MANAGER.VERBOSE")) {
                SP_LOG("Registering proxy geometry for non-proxy component: ", UnrealUtils::getStableName(non_proxy_component, true), " (material slot = ", i, ", proxy ID = ", proxy_id, ")");
            }
            registerProxyIdDescImpl(proxy_mesh_component_data, proxy_id, -1, non_proxy_component, non_proxy_component->GetMaterial(i));
            UMaterialInterface* material = createMaterialForProxyComponentMaterialSlot(proxy_id);
            SP_ASSERT(material);
            proxy_component->SetMaterial(i, material);
        }
    }

    // If we're using per-instance IDs, then we allocate a contiguous block of IDs for each material slot, and we let the
    // derived class store whatever per-instance custom data its per-instance materials need to render each instance
    // differently. If there are no instances, then there is nothing to render, so we fall back to allocating one ID for
    // each material slot.
    template <typename TProxyComponent, typename TNonProxyComponent> requires
        (std::same_as<TProxyComponent, UInstancedStaticMeshComponent>             && std::same_as<TNonProxyComponent, UInstancedStaticMeshComponent>) ||
        (std::same_as<TProxyComponent, UHierarchicalInstancedStaticMeshComponent> && std::same_as<TNonProxyComponent, UHierarchicalInstancedStaticMeshComponent>)
    void createProxyComponentMaterials(ProxyMeshComponentData* proxy_mesh_component_data, TProxyComponent* proxy_component, TNonProxyComponent* non_proxy_component)
    {
        int32_t num_instances = non_proxy_component->GetInstanceCount();
        bool use_per_instance_ids = use_per_instance_ids_ && num_instances > 0;
        int32_t num_material_slots = non_proxy_component->GetNumMaterials();

        if (use_per_instance_ids) {
            initializeProxyComponentPerInstanceCustomData(proxy_component, num_material_slots);
        }

        for (int32_t i = 0; i < num_material_slots; i++) {
            UMaterialInterface* material = nullptr;
            if (use_per_instance_ids) {
                uint32_t initial_proxy_id = allocateProxyIds(num_instances);
                if (Config::get<bool>("SP_CORE.PROXY_MESH_COMPONENT_MANAGER.VERBOSE")) {
                    SP_LOG("Registering proxy geometry for non-proxy component: ", UnrealUtils::getStableName(non_proxy_component, true), " (material slot = ", i, ", proxy IDs = ", initial_proxy_id, "-", initial_proxy_id + num_instances - 1, ")");
                }
                for (int32_t j = 0; j < num_instances; j++) {
                    uint32_t proxy_id = initial_proxy_id + j;
                    registerProxyIdDescImpl(proxy_mesh_component_data, proxy_id, j, non_proxy_component, non_proxy_component->GetMaterial(i));
                }
                material = createPerInstanceMaterialForProxyComponentMaterialSlot(initial_proxy_id, i);
            } else {
                uint32_t proxy_id = allocateProxyIds(1);
                if (Config::get<bool>("SP_CORE.PROXY_MESH_COMPONENT_MANAGER.VERBOSE")) {
                    SP_LOG("Registering proxy geometry for non-proxy component: ", UnrealUtils::getStableName(non_proxy_component, true), " (material slot = ", i, ", proxy ID = ", proxy_id, ")");
                }
                registerProxyIdDescImpl(proxy_mesh_component_data, proxy_id, -1, non_proxy_component, non_proxy_component->GetMaterial(i));
                material = createMaterialForProxyComponentMaterialSlot(proxy_id);
            }
            SP_ASSERT(material);
            proxy_component->SetMaterial(i, material);
        }
    }

    template <typename TProxyComponent> requires
        std::same_as<TProxyComponent, UStaticMeshComponent>          ||
        std::same_as<TProxyComponent, USplineMeshComponent>          ||
        std::same_as<TProxyComponent, UInstancedStaticMeshComponent> ||
        std::same_as<TProxyComponent, UHierarchicalInstancedStaticMeshComponent>
    static void markProxyComponentDirty(TProxyComponent* proxy_component)
    {
        proxy_component->MarkRenderTransformDirty();
        proxy_component->MarkRenderStateDirty();
    }

    template <typename TProxyComponent> requires
        std::same_as<TProxyComponent, USkeletalMeshComponent>
    static void markProxyComponentDirty(TProxyComponent* proxy_component)
    {
        proxy_component->RefreshBoneTransforms();
        proxy_component->InvalidateCachedBounds();
        proxy_component->MarkRenderTransformDirty();
        proxy_component->MarkRenderDynamicDataDirty();
    }

public:
    UWorld* getWorld() const
    {
        SP_ASSERT(isInitialized());
        return getOwner()->GetWorld();
    }

    AActor* getOwner() const
    {
        SP_ASSERT(isInitialized());
        AActor* owner = Unreal::toPtr(owner_);
        SP_ASSERT(owner);
        return owner;
    }

    //
    // Helper functions for encoding IDs as colors. The reserved ID is never allocated, and is used as the clear color
    // in USpSceneCaptureComponent2D::Initialize() for render targets that use the proxy system (i.e., if
    // ProxyMeshComponentManagerClass is set), so clear color pixels can be distinguished from rendered geometry.
    //

    static FLinearColor getReservedIdAsLinearColor()
    {
        return getIdAsLinearColor(getReservedId());
    }

    static uint32_t getReservedId()
    {
        return 0x00ffff00;
    }

protected:
    static FLinearColor getIdAsLinearColor(uint32_t id)
    {
        SP_ASSERT(id > 0 && id <= 0xffffff);
        float r = static_cast<float>((id >> 16) & 0xff) / 255.0f;
        float g = static_cast<float>((id >>  8) & 0xff) / 255.0f;
        float b = static_cast<float>((id >>  0) & 0xff) / 255.0f;
        float a = 1.0f;
        return FLinearColor(r, g, b, a);
    }

private:

    //
    // ProxyMeshComponentManager interface. Derived classes (e.g., ProxyIdsComponentManager) override these functions to
    // choose whether proxy components are hidden in the viewport, and which material to use for each proxy component
    // material slot. Called from createProxyIds(...) and createProxyComponentMaterials(...). These functions are
    // private because derived classes override them but don't call them.
    //

    virtual bool shouldProxyComponentBeHiddenInViewport(UPrimitiveComponent* non_proxy_component) const = 0;
    virtual UMaterialInterface* createMaterialForProxyComponentMaterialSlot(uint32_t id) = 0;

    // Used by createProxyComponentMaterials(...) for instanced static mesh components when per-instance IDs are enabled.
    // Instance i in material slot material_slot_index has ID initial_id + i, and the material returned for each slot can
    // read the per-instance custom data written by initializeProxyComponentPerInstanceCustomData(...).
    virtual void initializeProxyComponentPerInstanceCustomData(UInstancedStaticMeshComponent* proxy_component, int32_t num_material_slots) = 0;
    virtual UMaterialInterface* createPerInstanceMaterialForProxyComponentMaterialSlot(uint32_t initial_id, int32_t material_slot_index) = 0;

    // Used by createProxyIds(...) for components that don't have proxy geometry. Returns the color that the hair group,
    // material slot, or instance with ID id is drawn with, packed as 8-bit RGB in the same way as proxy IDs, see getIdAsLinearColor(...)
    // and SpProxyIdRenderer::overwriteSceneColorWithAllShowOnlyComponentProxyIds_RenderThread(...). Must not return the
    // reserved ID.
    virtual uint32_t createColorForProxyId(uint32_t id) = 0;

    bool isVisible(UPrimitiveComponent* non_proxy_component) const
    {
        SP_ASSERT(non_proxy_component);

        AActor* owner = non_proxy_component->GetOwner();
        if (!owner) {
            return false;
        }

        UWorld* world = non_proxy_component->GetWorld();
        if (!world) {
            return false;
        }

        if (world->IsGameWorld()) {
            if (owner->IsHidden()) {
                return false;
            } else {
                return non_proxy_component->IsVisible();
            }
        } else {
            #if WITH_EDITOR // defined in an auto-generated header
                if (owner->IsHiddenEd()) {
                    return false;
                } else if (owner->IsTemporarilyHiddenInEditor()) {
                    return false;
                } else {
                    return non_proxy_component->IsVisibleInEditor();
                }
            #else
                return false;
            #endif
        }
    }

    bool isAllowed(UPrimitiveComponent* non_proxy_component) const
    {
        SP_ASSERT(non_proxy_component);

        TWeakObjectPtr<UPrimitiveComponent> non_proxy_component_ptr = non_proxy_component;
        TWeakObjectPtr<AActor> owner_ptr = non_proxy_component->GetOwner();

        // if either allow list is non-empty, the component must be explicitly allowed
        if (!allowed_actors_.empty() || !allowed_components_.empty()) {
            if (!Std::contains(allowed_components_, non_proxy_component_ptr) && !Std::contains(allowed_actors_, owner_ptr)) {
                return false;
            }
        }

        // if either ignore list is non-empty, the component must not be ignored
        if (Std::contains(ignored_components_, non_proxy_component_ptr) || Std::contains(ignored_actors_, owner_ptr)) {
            return false;
        }

        return true;
    }

    void registerProxyIdDescImpl(ProxyMeshComponentData* proxy_mesh_component_data, uint32_t proxy_id, int32_t instance_id, UPrimitiveComponent* non_proxy_component, UMaterialInterface* non_proxy_material)
    {
        SP_ASSERT(proxy_mesh_component_data);
        SP_ASSERT(proxy_ids_.contains(proxy_id));

        ProxyIdDesc proxy_id_desc;
        proxy_id_desc.proxy_id_            = proxy_id;
        proxy_id_desc.is_valid_               = true;
        proxy_id_desc.has_proxy_geometry_     = Unreal::isSet(proxy_mesh_component_data->proxy_component_);
        proxy_id_desc.non_proxy_component_    = non_proxy_component;
        proxy_id_desc.non_proxy_material_     = non_proxy_material;
        proxy_id_desc.instance_id_            = instance_id;

        Std::insert(proxy_id_descs_, proxy_id, proxy_id_desc);
        Std::insert(proxy_mesh_component_data->proxy_ids_, proxy_id);
    }

    void destroyProxyIdsImpl(ProxyMeshComponentData* proxy_mesh_component_data)
    {
        SP_ASSERT(proxy_mesh_component_data);

        for (auto proxy_id : proxy_mesh_component_data->proxy_ids_) {
            if (Config::get<bool>("SP_CORE.PROXY_MESH_COMPONENT_MANAGER.VERBOSE")) {
                SP_LOG("Invalidating proxy geometry (proxy ID = ", proxy_id, ")");
            }
            invalidateProxyIdDescImpl(proxy_id);
        }

        // Components that don't have proxy geometry don't have proxy components, see createProxyIds(...). We check Unreal::isSet(...)
        // rather than validity, so we still assert if a proxy component was destroyed by someone other than us.
        if (Unreal::isSet(proxy_mesh_component_data->proxy_component_)) {
            UPrimitiveComponent* proxy_component = Unreal::toPtr(proxy_mesh_component_data->proxy_component_);
            SP_ASSERT(proxy_component);
            UnrealUtils::destroyComponentOutsideOwnerConstructor(proxy_component);
            SP_ASSERT(!Unreal::isValid(proxy_mesh_component_data->proxy_component_));
            proxy_mesh_component_data->proxy_component_ = nullptr;
        }

        proxy_mesh_component_data->non_proxy_component_ = nullptr;
    }

    void invalidateProxyIdDescImpl(uint32_t proxy_id)
    {
        ProxyIdDesc& proxy_id_desc = proxy_id_descs_.at(proxy_id);

        proxy_id_desc.is_valid_               = false;
        proxy_id_desc.has_proxy_geometry_     = false;
        proxy_id_desc.non_proxy_component_    = nullptr;
        proxy_id_desc.non_proxy_material_     = nullptr;
    }

    void unregisterProxyIdDescImpl(uint32_t proxy_id)
    {
        Std::remove(proxy_ids_, proxy_id);
        Std::remove(proxy_id_descs_, proxy_id);
    }

    // Allocates a contiguous block of num_ids IDs, and returns the initial ID in the block.
    uint32_t allocateProxyIds(uint32_t num_ids)
    {
        uint32_t initial_proxy_id = getContiguousIds(num_ids, proxy_id_initial_guess_, proxy_ids_);
        proxy_id_initial_guess_ = initial_proxy_id + num_ids;
        for (uint32_t i = 0; i < num_ids; i++) {
            Std::insert(proxy_ids_, initial_proxy_id + i);
        }
        return initial_proxy_id;
    }

    TWeakObjectPtr<AActor> owner_;

    std::map<uint32_t, ProxyIdDesc> proxy_id_descs_;
    std::set<uint32_t> proxy_ids_;                                    // all allocated IDs, including the reserved ID, which has no desc
    std::map<uint32_t, ProxyMeshComponentData> show_only_components_; // keyed by non-proxy component ID
    uint32_t proxy_id_initial_guess_ = 1;
    bool use_per_instance_ids_ = true;

    std::vector<TWeakObjectPtr<AActor>> allowed_actors_;
    std::vector<TWeakObjectPtr<UPrimitiveComponent>> allowed_components_;
    std::vector<TWeakObjectPtr<AActor>> ignored_actors_;
    std::vector<TWeakObjectPtr<UPrimitiveComponent>> ignored_components_;
};

//
// ProxyIdsComponentManager and ProxyIdsComponentManagerVisualizer implement two proxy strategies by overriding the ProxyMeshComponentManager
// interface. ProxyIdsComponentManager assigns each proxy component material slot an emissive material whose color
// encodes the slot's ID, and hides proxy components in the viewport, so they are only visible to scene captures. This
// way, a scene capture can render a segmentation image whose pixels can be mapped back to non-proxy components and
// materials via getProxyIdDescs(). For instanced static mesh components, each slot can instead get a per-instance
// emissive material that computes a different ID for each instance. ProxyIdsComponentManagerVisualizer assigns each
// slot a diffuse material with a scaled random color (a different scaled random color for each instance in instanced
// static mesh components), and keeps proxy components visible in the viewport, so users can inspect the segmentation in
// the editor. Grooms and non-Nanite mesh components don't get proxy components, so each hair group, material slot, or
// instance instead gets the color that it is drawn with, i.e., its ID for ProxyIdsComponentManager, or a random color
// for ProxyIdsComponentManagerVisualizer, see createProxyIds(...).
//

class ProxyIdsComponentManager : public ProxyMeshComponentManager
{
public:
    ProxyIdsComponentManager(AActor* owner) : ProxyMeshComponentManager(owner) {}

protected:

    // ProxyComponentManager<...> interface

    void initializeImpl() override
    {
        SP_ASSERT(isInitialized());

        ProxyMeshComponentManager::initializeImpl();

        emissive_material_           = TStrongObjectPtr<UMaterialInterface>(LoadObject<UMaterialInterface>(nullptr, Unreal::toTCharPtr("/SpCore/Materials/M_SpProxyId_Emissive.M_SpProxyId_Emissive")));
        emissive_instanced_material_ = TStrongObjectPtr<UMaterialInterface>(LoadObject<UMaterialInterface>(nullptr, Unreal::toTCharPtr("/SpCore/Materials/M_SpProxyId_Emissive_Instanced.M_SpProxyId_Emissive_Instanced")));

        SP_ASSERT(emissive_material_.Get());
        SP_ASSERT(emissive_instanced_material_.Get());
    }

    void terminateImpl() override
    {
        SP_ASSERT(isInitialized());

        emissive_instanced_material_.Reset();
        emissive_material_.Reset();

        ProxyMeshComponentManager::terminateImpl();
    }

private:

    // ProxyMeshComponentManager interface

    bool shouldProxyComponentBeHiddenInViewport(UPrimitiveComponent* non_proxy_component) const override { return true; }

    UMaterialInterface* createMaterialForProxyComponentMaterialSlot(uint32_t id) override
    {
        SP_ASSERT(emissive_material_.Get());
        UMaterialInstanceDynamic* new_material = UMaterialInstanceDynamic::Create(emissive_material_.Get(), getOwner());
        SP_ASSERT(new_material);
        FLinearColor color = getIdAsLinearColor(id);
        new_material->SetVectorParameterValue("EmissiveColor", color);
        return new_material;
    }

    // M_SpProxyId_Emissive_Instanced computes each instance's ID as InitialId + PerInstanceCustomData[0], so we store
    // each instance's index as its custom data.
    void initializeProxyComponentPerInstanceCustomData(UInstancedStaticMeshComponent* proxy_component, int32_t num_material_slots) override
    {
        SP_ASSERT(proxy_component);
        bool mark_render_state_dirty = false;
        proxy_component->SetNumCustomDataFloats(1);
        for (int32_t i = 0; i < proxy_component->GetInstanceCount(); i++) {
            proxy_component->SetCustomDataValue(i, 0, static_cast<float>(i), mark_render_state_dirty);
        }
    }

    UMaterialInterface* createPerInstanceMaterialForProxyComponentMaterialSlot(uint32_t initial_id, int32_t material_slot_index) override
    {
        SP_ASSERT(emissive_instanced_material_.Get());
        SP_ASSERT(initial_id > 0 && initial_id <= 0xffffff); // must be exactly representable as a float
        UMaterialInstanceDynamic* material = UMaterialInstanceDynamic::Create(emissive_instanced_material_.Get(), getOwner());
        SP_ASSERT(material);
        material->SetScalarParameterValue("InitialId", static_cast<float>(initial_id));
        return material;
    }

    uint32_t createColorForProxyId(uint32_t id) override { return id; }

    TStrongObjectPtr<UMaterialInterface> emissive_material_;
    TStrongObjectPtr<UMaterialInterface> emissive_instanced_material_;
};


class ProxyIdsComponentManagerVisualizer : public ProxyMeshComponentManager
{
public:
    ProxyIdsComponentManagerVisualizer(AActor* owner) : ProxyMeshComponentManager(owner) {}

    // Only affects proxy components that are created after calling this function, see createDiffuseColor().
    void setDiffuseColorScale(float value) { diffuse_color_scale_ = value; }

protected:

    // ProxyComponentManager<...> interface

    void initializeImpl() override
    {
        SP_ASSERT(isInitialized());

        ProxyMeshComponentManager::initializeImpl();

        diffuse_material_           = TStrongObjectPtr<UMaterialInterface>(LoadObject<UMaterialInterface>(nullptr, Unreal::toTCharPtr("/SpCore/Materials/M_SpProxyId_Diffuse.M_SpProxyId_Diffuse")));
        diffuse_instanced_material_ = TStrongObjectPtr<UMaterialInterface>(LoadObject<UMaterialInterface>(nullptr, Unreal::toTCharPtr("/SpCore/Materials/M_SpProxyId_Diffuse_Instanced.M_SpProxyId_Diffuse_Instanced")));

        SP_ASSERT(diffuse_material_.Get());
        SP_ASSERT(diffuse_instanced_material_.Get());
    }

    void terminateImpl() override
    {
        SP_ASSERT(isInitialized());

        diffuse_instanced_material_.Reset();
        diffuse_material_.Reset();

        ProxyMeshComponentManager::terminateImpl();
    }

private:

    // ProxyMeshComponentManager interface

    bool shouldProxyComponentBeHiddenInViewport(UPrimitiveComponent* non_proxy_component) const override { return false; }

    UMaterialInterface* createMaterialForProxyComponentMaterialSlot(uint32_t id) override
    {
        SP_ASSERT(diffuse_material_.Get());
        UMaterialInstanceDynamic* material = UMaterialInstanceDynamic::Create(diffuse_material_.Get(), getOwner());
        SP_ASSERT(material);
        FLinearColor color = createDiffuseColor();
        material->SetVectorParameterValue("BaseColor", color);
        return material;
    }

    // M_SpProxyId_Diffuse_Instanced reads each instance's base color from a table in its per-instance custom data, with
    // one RGB color for each material slot at index 3*MaterialSlotIndex, so we fill the table with scaled random colors,
    // see createDiffuseColor().
    void initializeProxyComponentPerInstanceCustomData(UInstancedStaticMeshComponent* proxy_component, int32_t num_material_slots) override
    {
        SP_ASSERT(proxy_component);
        bool mark_render_state_dirty = false;
        proxy_component->SetNumCustomDataFloats(3*num_material_slots);
        for (int32_t i = 0; i < proxy_component->GetInstanceCount(); i++) {
            for (int32_t j = 0; j < num_material_slots; j++) {
                FLinearColor color = createDiffuseColor();
                proxy_component->SetCustomDataValue(i, 3*j + 0, color.R, mark_render_state_dirty);
                proxy_component->SetCustomDataValue(i, 3*j + 1, color.G, mark_render_state_dirty);
                proxy_component->SetCustomDataValue(i, 3*j + 2, color.B, mark_render_state_dirty);
            }
        }
    }

    UMaterialInterface* createPerInstanceMaterialForProxyComponentMaterialSlot(uint32_t initial_id, int32_t material_slot_index) override
    {
        SP_ASSERT(diffuse_instanced_material_.Get());
        UMaterialInstanceDynamic* new_material = UMaterialInstanceDynamic::Create(diffuse_instanced_material_.Get(), getOwner());
        SP_ASSERT(new_material);
        new_material->SetScalarParameterValue("MaterialSlotIndex", static_cast<float>(material_slot_index));
        return new_material;
    }

    // Components that don't have proxy geometry are drawn with a constant color rather than a diffuse material, so we
    // quantize a random color in linear space, which is how it's written to scene color, see SpProxyIdRenderer::overwriteSceneColorWithAllShowOnlyComponentProxyIds_RenderThread(...).
    uint32_t createColorForProxyId(uint32_t id) override
    {
        uint32_t color = getReservedId();
        while (color == getReservedId()) {
            FColor random_color = FLinearColor(FColor::MakeRandomColor()).QuantizeRound();
            color = (static_cast<uint32_t>(random_color.R) << 16) | (static_cast<uint32_t>(random_color.G) << 8) | static_cast<uint32_t>(random_color.B);
        }
        return color;
    }

    // Proxy components are drawn with a lit diffuse material, and components that don't have proxy geometry are drawn
    // with a constant color, so they would look similar if they both used full-brightness random colors. So we scale
    // the diffuse colors (e.g., to darken them), which makes it easy to distinguish proxy components from components
    // that don't have proxy geometry.
    FLinearColor createDiffuseColor() const
    {
        return FLinearColor(FColor::MakeRandomColor())*diffuse_color_scale_;
    }

    float diffuse_color_scale_ = 1.0f;

    TStrongObjectPtr<UMaterialInterface> diffuse_material_;
    TStrongObjectPtr<UMaterialInterface> diffuse_instanced_material_;
};
