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

#include <Components/HierarchicalInstancedStaticMeshComponent.h>
#include <Components/InstancedStaticMeshComponent.h>
#include <Components/SceneComponent.h>
#include <Components/SkeletalMeshComponent.h>
#include <Components/StaticMeshComponent.h>
#include <Containers/Array.h>
#include <Engine/CollisionProfile.h>        // UCollisionProfile
#include <Engine/EngineBaseTypes.h>         // ELevelTick
#include <Engine/EngineTypes.h>             // ECollisionEnabled
#include <Engine/World.h>
#include <GameFramework/Actor.h>
#include <Materials/MaterialInstanceDynamic.h>
#include <Materials/MaterialInterface.h>
#include <Math/Color.h>
#include <Math/Transform.h>                 // FTransform
#include <UObject/ObjectMacros.h>           // RF_Transient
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

class USceneComponent;
struct FActorComponentTickFunction;

struct MeshProxyComponentData
{
    TWeakObjectPtr<USceneComponent> proxy_component_; // could be a vector but we currently create one proxy component per non-proxy component
    std::set<uint32_t> proxy_ids_;
};

struct MeshProxyGeometryDesc
{
    uint32_t proxy_id_ = 0;
    int32_t instance_id_ = -1; // -1 for non-instanced components, or if per-instance IDs are disabled
    bool is_valid_ = false;
    TWeakObjectPtr<USceneComponent> non_proxy_component_;
    TWeakObjectPtr<UMaterialInterface> non_proxy_material_;
};

//
// MeshProxyComponentManager inherits ProxyComponentManager<MeshProxyComponentManager, MeshProxyComponentData>
// (CRTP) and owns per-material-slot proxy geometry bookkeeping. Derived classes (e.g., ProxyIdsMeshProxyComponentManager)
// override the virtual methods to customize material creation.
//

class MeshProxyComponentManager : public ProxyComponentManager<MeshProxyComponentManager, MeshProxyComponentData>
{
public:
    MeshProxyComponentManager() = delete;
    MeshProxyComponentManager(AActor* owner)
    {
        SP_ASSERT(owner);
        owner_ = owner;
    }

    virtual ~MeshProxyComponentManager() = default;

protected:

    //
    // ProxyComponentManager<...> interface. Called from ProxyComponentManager<...>::initialize() and
    // ProxyComponentManager<...>::terminate().
    //

    void initializeImpl() override
    {
        ProxyComponentManager::initializeImpl();

        SP_ASSERT(mesh_proxy_geometry_descs_.empty());
        SP_ASSERT(proxy_ids_.empty());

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
        SP_ASSERT(mesh_proxy_geometry_descs_.empty());
        SP_ASSERT(proxy_ids_ == std::set<uint32_t>({getReservedId()}));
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
    // Called from ASpMeshProxyComponentManager, e.g., when returning proxy geometry descs, allow lists, and ignore lists
    // to Python.
    //

    const std::map<uint32_t, MeshProxyGeometryDesc>& getMeshProxyGeometryDescs() const { return mesh_proxy_geometry_descs_; }

    std::vector<AActor*> getAllowedActors() const
    {
        std::vector<AActor*> allowed_actors = Unreal::toPtr(allowed_actors_);
        SP_ASSERT(Unreal::isValid(allowed_actors));
        return allowed_actors;
    }

    void setAllowedActors(const std::vector<AActor*>& allowed_actors)
    {
        SP_ASSERT(Unreal::isValid(allowed_actors));
        allowed_actors_ = Std::toVector<TWeakObjectPtr<AActor>>(allowed_actors);
    }

    std::vector<USceneComponent*> getAllowedComponents() const
    {
        std::vector<USceneComponent*> allowed_components = Unreal::toPtr(allowed_components_);
        SP_ASSERT(Unreal::isValid(allowed_components));
        return allowed_components;
    }

    void setAllowedComponents(const std::vector<USceneComponent*>& allowed_components)
    {
        SP_ASSERT(Unreal::isValid(allowed_components));
        allowed_components_ = Std::toVector<TWeakObjectPtr<USceneComponent>>(allowed_components);
    }

    std::vector<AActor*> getIgnoredActors() const
    {
        std::vector<AActor*> ignored_actors = Unreal::toPtr(ignored_actors_);
        SP_ASSERT(Unreal::isValid(ignored_actors));
        return ignored_actors;
    }

    void setIgnoredActors(const std::vector<AActor*>& ignored_actors)
    {
        SP_ASSERT(Unreal::isValid(ignored_actors));
        ignored_actors_ = Std::toVector<TWeakObjectPtr<AActor>>(ignored_actors);
    }

    std::vector<USceneComponent*> getIgnoredComponents() const
    {
        std::vector<USceneComponent*> ignored_components = Unreal::toPtr(ignored_components_);
        SP_ASSERT(Unreal::isValid(ignored_components));
        return ignored_components;
    }

    void setIgnoredComponents(const std::vector<USceneComponent*>& ignored_components)
    {
        SP_ASSERT(Unreal::isValid(ignored_components));
        ignored_components_ = Std::toVector<TWeakObjectPtr<USceneComponent>>(ignored_components);
    }

    // If use_per_instance_ids_ is true, then each instance in an instanced static mesh component gets its own ID for
    // each material slot. Otherwise, all instances share one ID for each material slot. Changes only affect proxy
    // components that are created after the change, so users need to rebuild the proxy components after changing this
    // flag.
    bool getUsePerInstanceIds() const { return use_per_instance_ids_; }
    void setUsePerInstanceIds(bool value) { use_per_instance_ids_ = value; }

    //
    // ProxyComponentManager<...> CRTP interface. These functions are called from ProxyComponentManager<...>.
    //

    // Calls func for each non-proxy component type that gets proxy components, so func must be a templated lambda that
    // takes the type as a template parameter. To support a new non-proxy component type, add it here.
    template <typename TFunc>
    static void forEachNonProxyComponentType(const TFunc& func)
    {
        func.template operator()<UStaticMeshComponent>();
        func.template operator()<USkeletalMeshComponent>();
        func.template operator()<UInstancedStaticMeshComponent>();
        func.template operator()<UHierarchicalInstancedStaticMeshComponent>();
    }

    template <typename TMeshComponent> requires
        std::same_as<TMeshComponent, UStaticMeshComponent> ||
        std::same_as<TMeshComponent, USkeletalMeshComponent> ||
        std::same_as<TMeshComponent, UInstancedStaticMeshComponent> ||
        std::same_as<TMeshComponent, UHierarchicalInstancedStaticMeshComponent>
    bool shouldCreateProxiesForComponent(TMeshComponent* non_proxy_component) const
    {
        SP_ASSERT(non_proxy_component->GetClass() == TMeshComponent::StaticClass());
        return isVisible(non_proxy_component) && isAllowed(non_proxy_component);
    }

    template <typename TMeshComponent> requires
        std::same_as<TMeshComponent, UStaticMeshComponent> ||
        std::same_as<TMeshComponent, USkeletalMeshComponent> ||
        std::same_as<TMeshComponent, UInstancedStaticMeshComponent> ||
        std::same_as<TMeshComponent, UHierarchicalInstancedStaticMeshComponent>
    bool shouldDestroyProxiesForComponent(TMeshComponent* non_proxy_component) const
    {
        SP_ASSERT(non_proxy_component->GetClass() == TMeshComponent::StaticClass());
        return !shouldCreateProxiesForComponent(non_proxy_component);
    }

    template <typename TStaticMeshComponent> requires
        std::same_as<TStaticMeshComponent, UStaticMeshComponent>
    MeshProxyComponentData createProxyComponents(TStaticMeshComponent* non_proxy_component)
    {
        MeshProxyComponentData mesh_proxy_component_data;

        std::string proxy_component_name = getProxyComponentLongNamePrefix(non_proxy_component);
        TStaticMeshComponent* proxy_component = UnrealUtils::createSceneComponentOutsideOwnerConstructor<TStaticMeshComponent>(getOwner(), non_proxy_component, proxy_component_name, RF_Transient);
        SP_ASSERT(proxy_component);

        mesh_proxy_component_data.proxy_component_ = proxy_component;

        bool new_visibility;
        bool propagate_to_children;

        // set visibility to false while configuring our proxy component
        new_visibility = false;
        propagate_to_children = true;
        proxy_component->SetVisibility(new_visibility, propagate_to_children);

        // configure component
        proxy_component->SetStaticMesh(non_proxy_component->GetStaticMesh());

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

        for (int i = 0; i < non_proxy_component->GetNumMaterials(); i++) {
            uint32_t proxy_id = allocateProxyIds(1);
            if (Config::get<bool>("SP_CORE.MESH_PROXY_COMPONENT_MANAGER.VERBOSE")) {
                SP_LOG("Registering proxy geometry for non-proxy component: ", UnrealUtils::getStableName(non_proxy_component), " (material slot = ", i, ", ID = ", proxy_id, ")");
            }
            registerMeshProxyGeometryImpl(&mesh_proxy_component_data, proxy_id, -1, non_proxy_component, non_proxy_component->GetMaterial(i));
            UMaterialInterface* material = createMaterialForProxyComponentMaterialSlot(proxy_id);
            SP_ASSERT(material);
            proxy_component->SetMaterial(i, material);
        }

        // mark as dirty
        proxy_component->MarkRenderTransformDirty();
        proxy_component->MarkRenderStateDirty();

        // tick
        float delta_time = 0.0f;
        ELevelTick level_tick = ELevelTick::LEVELTICK_All;
        FActorComponentTickFunction* this_tick_function = nullptr;
        proxy_component->TickComponent(delta_time, level_tick, this_tick_function);

        // set visibility back to true now that we're finished configuring
        new_visibility = true;
        propagate_to_children = true;
        proxy_component->SetVisibility(new_visibility, propagate_to_children);

        return mesh_proxy_component_data;
    }

    template <typename TSkeletalMeshComponent> requires
        std::same_as<TSkeletalMeshComponent, USkeletalMeshComponent>
    MeshProxyComponentData createProxyComponents(TSkeletalMeshComponent* non_proxy_component)
    {
        MeshProxyComponentData mesh_proxy_component_data;

        std::string proxy_component_name = getProxyComponentLongNamePrefix(non_proxy_component);
        TSkeletalMeshComponent* proxy_component = UnrealUtils::createSceneComponentOutsideOwnerConstructor<TSkeletalMeshComponent>(getOwner(), non_proxy_component, proxy_component_name, RF_Transient);
        SP_ASSERT(proxy_component);

        mesh_proxy_component_data.proxy_component_ = proxy_component;

        bool new_visibility;
        bool propagate_to_children;

        // set visibility to false while configuring our proxy component
        new_visibility = false;
        propagate_to_children = true;
        proxy_component->SetVisibility(new_visibility, propagate_to_children);

        // configure component
        proxy_component->SetSkeletalMesh(non_proxy_component->GetSkeletalMeshAsset());
        proxy_component->SetLeaderPoseComponent(non_proxy_component);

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

        for (int i = 0; i < non_proxy_component->GetNumMaterials(); i++) {
            uint32_t proxy_id = allocateProxyIds(1);
            if (Config::get<bool>("SP_CORE.MESH_PROXY_COMPONENT_MANAGER.VERBOSE")) {
                SP_LOG("Registering proxy geometry for non-proxy component: ", UnrealUtils::getStableName(non_proxy_component), " (material slot = ", i, ", ID = ", proxy_id, ")");
            }
            registerMeshProxyGeometryImpl(&mesh_proxy_component_data, proxy_id, -1, non_proxy_component, non_proxy_component->GetMaterial(i));
            UMaterialInterface* material = createMaterialForProxyComponentMaterialSlot(proxy_id);
            SP_ASSERT(material);
            proxy_component->SetMaterial(i, material);
        }

        // mark as dirty
        proxy_component->RefreshBoneTransforms();
        proxy_component->InvalidateCachedBounds();
        proxy_component->MarkRenderTransformDirty();
        proxy_component->MarkRenderDynamicDataDirty();

        // tick
        float delta_time = 0.0f;
        ELevelTick level_tick = ELevelTick::LEVELTICK_All;
        FActorComponentTickFunction* this_tick_function = nullptr;
        proxy_component->TickComponent(delta_time, level_tick, this_tick_function);

        // set visibility back to true now that we're finished configuring
        new_visibility = true;
        propagate_to_children = true;
        proxy_component->SetVisibility(new_visibility, propagate_to_children);

        return mesh_proxy_component_data;
    }

    template <typename TInstancedStaticMeshComponent> requires
        std::same_as<TInstancedStaticMeshComponent, UInstancedStaticMeshComponent> ||
        std::same_as<TInstancedStaticMeshComponent, UHierarchicalInstancedStaticMeshComponent>
    MeshProxyComponentData createProxyComponents(TInstancedStaticMeshComponent* non_proxy_component)
    {
        MeshProxyComponentData mesh_proxy_component_data;

        std::string proxy_component_name = getProxyComponentLongNamePrefix(non_proxy_component);
        TInstancedStaticMeshComponent* proxy_component = UnrealUtils::createSceneComponentOutsideOwnerConstructor<TInstancedStaticMeshComponent>(getOwner(), non_proxy_component, proxy_component_name, RF_Transient);
        SP_ASSERT(proxy_component);

        mesh_proxy_component_data.proxy_component_ = proxy_component;

        bool new_visibility;
        bool propagate_to_children;

        // set visibility to false while configuring our proxy component
        new_visibility = false;
        propagate_to_children = true;
        proxy_component->SetVisibility(new_visibility, propagate_to_children);

        // configure component
        proxy_component->SetStaticMesh(non_proxy_component->GetStaticMesh());
        proxy_component->SetCullDistances(non_proxy_component->InstanceStartCullDistance, non_proxy_component->InstanceEndCullDistance);

        int num_instances = non_proxy_component->GetInstanceCount();

        // copy instance transforms in local space, because our proxy component is attached to the non-proxy component
        TArray<FTransform> instance_transforms;
        for (int i = 0; i < num_instances; i++) {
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

        // If we're using per-instance IDs, then we allocate a contiguous block of IDs for each material slot, and we
        // let the derived class store whatever per-instance custom data its per-instance materials need to render each
        // instance differently. If there are no instances, then there is nothing to render, so we fall back to
        // allocating one ID for each material slot.

        bool use_per_instance_ids = use_per_instance_ids_ && num_instances > 0;
        int num_material_slots = non_proxy_component->GetNumMaterials();

        if (use_per_instance_ids) {
            initializeProxyComponentPerInstanceCustomData(proxy_component, num_material_slots);
        }

        for (int i = 0; i < num_material_slots; i++) {
            UMaterialInterface* material = nullptr;
            if (use_per_instance_ids) {
                uint32_t initial_proxy_id = allocateProxyIds(num_instances);
                if (Config::get<bool>("SP_CORE.MESH_PROXY_COMPONENT_MANAGER.VERBOSE")) {
                    SP_LOG("Registering proxy geometry for non-proxy component: ", UnrealUtils::getStableName(non_proxy_component), " (material slot = ", i, ", IDs = ", initial_proxy_id, "-", initial_proxy_id + num_instances - 1, ")");
                }
                for (int j = 0; j < num_instances; j++) {
                    uint32_t proxy_id = initial_proxy_id + j;
                    registerMeshProxyGeometryImpl(&mesh_proxy_component_data, proxy_id, j, non_proxy_component, non_proxy_component->GetMaterial(i));
                }
                material = createPerInstanceMaterialForProxyComponentMaterialSlot(initial_proxy_id, i);
            } else {
                uint32_t proxy_id = allocateProxyIds(1);
                if (Config::get<bool>("SP_CORE.MESH_PROXY_COMPONENT_MANAGER.VERBOSE")) {
                    SP_LOG("Registering proxy geometry for non-proxy component: ", UnrealUtils::getStableName(non_proxy_component), " (material slot = ", i, ", ID = ", proxy_id, ")");
                }
                registerMeshProxyGeometryImpl(&mesh_proxy_component_data, proxy_id, -1, non_proxy_component, non_proxy_component->GetMaterial(i));
                material = createMaterialForProxyComponentMaterialSlot(proxy_id);
            }
            SP_ASSERT(material);
            proxy_component->SetMaterial(i, material);
        }

        // mark as dirty
        proxy_component->MarkRenderTransformDirty();
        proxy_component->MarkRenderStateDirty();

        // tick
        float delta_time = 0.0f;
        ELevelTick level_tick = ELevelTick::LEVELTICK_All;
        FActorComponentTickFunction* this_tick_function = nullptr;
        proxy_component->TickComponent(delta_time, level_tick, this_tick_function);

        // set visibility back to true now that we're finished configuring
        new_visibility = true;
        propagate_to_children = true;
        proxy_component->SetVisibility(new_visibility, propagate_to_children);

        return mesh_proxy_component_data;
    }

    void destroyProxyComponents(MeshProxyComponentData* mesh_proxy_component_data)
    {
        SP_ASSERT(mesh_proxy_component_data);

        for (auto proxy_id : mesh_proxy_component_data->proxy_ids_) {
            if (Config::get<bool>("SP_CORE.MESH_PROXY_COMPONENT_MANAGER.VERBOSE")) {
                SP_LOG("Invalidating proxy geometry (ID = ", proxy_id, ")");
            }
            invalidateMeshProxyGeometryImpl(proxy_id);
        }

        USceneComponent* proxy_component = Unreal::toPtr(mesh_proxy_component_data->proxy_component_);
        SP_ASSERT(proxy_component);
        UnrealUtils::destroyComponentOutsideOwnerConstructor(proxy_component);
        SP_ASSERT(!Unreal::isValid(mesh_proxy_component_data->proxy_component_));
        mesh_proxy_component_data->proxy_component_ = nullptr;
    }

    void flushProxyComponents(MeshProxyComponentData* mesh_proxy_component_data)
    {
        SP_ASSERT(mesh_proxy_component_data);

        for (auto proxy_id : mesh_proxy_component_data->proxy_ids_) {
            if (Config::get<bool>("SP_CORE.MESH_PROXY_COMPONENT_MANAGER.VERBOSE")) {
                SP_LOG("Unregistering proxy geometry (ID = ", proxy_id, ")");
            }
            unregisterMeshProxyGeometryImpl(proxy_id);
        }
    }

    UWorld* getWorld() const
    {
        return getOwner()->GetWorld();
    }

    AActor* getOwner() const
    {
        AActor* owner = Unreal::toPtr(owner_);
        SP_ASSERT(owner);
        return owner;
    }

    //
    // Helper functions for encoding IDs as colors. The reserved ID is never allocated, and is used as the clear color
    // in USpSceneCaptureComponent2D::Initialize() for render targets that use the proxy system (i.e., if
    // MeshProxyComponentManagerClass is set), so clear color pixels can be distinguished from rendered geometry.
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
    // MeshProxyComponentManager interface. Derived classes (e.g., ProxyIdsMeshProxyComponentManager) override these
    // functions to choose whether proxy components are hidden in the viewport, and which material to use for each proxy
    // component material slot. Called from createProxyComponents(...). These functions are private because derived
    // classes override them but don't call them.
    //

    virtual bool shouldProxyComponentBeHiddenInViewport(USceneComponent* non_proxy_component) const = 0;
    virtual UMaterialInterface* createMaterialForProxyComponentMaterialSlot(uint32_t id) = 0;

    // Used by the instanced createProxyComponents(...) overload when per-instance IDs are enabled. Instance i in
    // material slot material_slot_index has ID initial_id + i, and the material returned for each slot can read the
    // per-instance custom data written by initializeProxyComponentPerInstanceCustomData(...).
    virtual void initializeProxyComponentPerInstanceCustomData(UInstancedStaticMeshComponent* proxy_component, int num_material_slots) = 0;
    virtual UMaterialInterface* createPerInstanceMaterialForProxyComponentMaterialSlot(uint32_t initial_id, int material_slot_index) = 0;

    bool isVisible(USceneComponent* non_proxy_component) const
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

    bool isAllowed(USceneComponent* non_proxy_component) const
    {
        SP_ASSERT(non_proxy_component);

        TWeakObjectPtr<USceneComponent> non_proxy_component_ptr = non_proxy_component;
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

    void registerMeshProxyGeometryImpl(MeshProxyComponentData* mesh_proxy_component_data, uint32_t proxy_id, int32_t instance_id, USceneComponent* non_proxy_component, UMaterialInterface* non_proxy_material)
    {
        SP_ASSERT(mesh_proxy_component_data);
        SP_ASSERT(proxy_ids_.contains(proxy_id));

        MeshProxyGeometryDesc mesh_proxy_geometry_desc;
        mesh_proxy_geometry_desc.proxy_id_            = proxy_id;
        mesh_proxy_geometry_desc.is_valid_            = true;
        mesh_proxy_geometry_desc.non_proxy_component_ = non_proxy_component;
        mesh_proxy_geometry_desc.non_proxy_material_  = non_proxy_material;
        mesh_proxy_geometry_desc.instance_id_         = instance_id;

        Std::insert(mesh_proxy_geometry_descs_, proxy_id, mesh_proxy_geometry_desc);
        Std::insert(mesh_proxy_component_data->proxy_ids_, proxy_id);
    }

    void invalidateMeshProxyGeometryImpl(uint32_t proxy_id)
    {
        MeshProxyGeometryDesc& mesh_proxy_geometry_desc = mesh_proxy_geometry_descs_.at(proxy_id);

        mesh_proxy_geometry_desc.is_valid_            = false;
        mesh_proxy_geometry_desc.non_proxy_component_ = nullptr;
        mesh_proxy_geometry_desc.non_proxy_material_  = nullptr;
    }

    void unregisterMeshProxyGeometryImpl(uint32_t proxy_id)
    {
        Std::remove(proxy_ids_, proxy_id);
        Std::remove(mesh_proxy_geometry_descs_, proxy_id);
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

    std::map<uint32_t, MeshProxyGeometryDesc> mesh_proxy_geometry_descs_;
    std::set<uint32_t> proxy_ids_; // all allocated IDs, including the reserved ID, which has no desc
    uint32_t proxy_id_initial_guess_ = 1;
    bool use_per_instance_ids_ = true;

    std::vector<TWeakObjectPtr<AActor>> allowed_actors_;
    std::vector<TWeakObjectPtr<USceneComponent>> allowed_components_;
    std::vector<TWeakObjectPtr<AActor>> ignored_actors_;
    std::vector<TWeakObjectPtr<USceneComponent>> ignored_components_;
};

//
// ProxyIdsMeshProxyComponentManager and ProxyIdsVisualizerMeshProxyComponentManager implement two proxy strategies by
// overriding the MeshProxyComponentManager interface. ProxyIdsMeshProxyComponentManager assigns each proxy component
// material slot an emissive material whose color encodes the slot's ID, and hides proxy components in the viewport, so
// they are only visible to scene captures. This way, a scene capture can render a segmentation image whose pixels can
// be mapped back to non-proxy components and materials via getMeshProxyGeometryDescs(). For instanced static mesh
// components, each slot can instead get a per-instance emissive material that computes a different ID for each
// instance. ProxyIdsVisualizerMeshProxyComponentManager assigns each slot a diffuse material with a random color (a
// different random color for each instance in instanced static mesh components), and keeps proxy components visible in
// the viewport, so users can inspect the segmentation in the editor.
//

class ProxyIdsMeshProxyComponentManager : public MeshProxyComponentManager
{
public:
    ProxyIdsMeshProxyComponentManager(AActor* owner) : MeshProxyComponentManager(owner) {}

protected:

    // ProxyComponentManager<...> interface

    void initializeImpl() override
    {
        MeshProxyComponentManager::initializeImpl();

        emissive_material_           = TStrongObjectPtr<UMaterialInterface>(LoadObject<UMaterialInterface>(nullptr, Unreal::toTCharPtr("/SpContent/Materials/M_SpProxyId_Emissive.M_SpProxyId_Emissive")));
        emissive_instanced_material_ = TStrongObjectPtr<UMaterialInterface>(LoadObject<UMaterialInterface>(nullptr, Unreal::toTCharPtr("/SpContent/Materials/M_SpProxyId_Emissive_Instanced.M_SpProxyId_Emissive_Instanced")));

        SP_ASSERT(emissive_material_.Get());
        SP_ASSERT(emissive_instanced_material_.Get());
    }

    void terminateImpl() override
    {
        emissive_instanced_material_.Reset();
        emissive_material_.Reset();

        MeshProxyComponentManager::terminateImpl();
    }

private:

    // MeshProxyComponentManager interface

    bool shouldProxyComponentBeHiddenInViewport(USceneComponent* non_proxy_component) const override { return true; }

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
    void initializeProxyComponentPerInstanceCustomData(UInstancedStaticMeshComponent* proxy_component, int num_material_slots) override
    {
        SP_ASSERT(proxy_component);
        bool mark_render_state_dirty = false;
        proxy_component->SetNumCustomDataFloats(1);
        for (int i = 0; i < proxy_component->GetInstanceCount(); i++) {
            proxy_component->SetCustomDataValue(i, 0, static_cast<float>(i), mark_render_state_dirty);
        }
    }

    UMaterialInterface* createPerInstanceMaterialForProxyComponentMaterialSlot(uint32_t initial_id, int material_slot_index) override
    {
        SP_ASSERT(emissive_instanced_material_.Get());
        SP_ASSERT(initial_id > 0 && initial_id <= 0xffffff); // must be exactly representable as a float
        UMaterialInstanceDynamic* material = UMaterialInstanceDynamic::Create(emissive_instanced_material_.Get(), getOwner());
        SP_ASSERT(material);
        material->SetScalarParameterValue("InitialId", static_cast<float>(initial_id));
        return material;
    }

    TStrongObjectPtr<UMaterialInterface> emissive_material_;
    TStrongObjectPtr<UMaterialInterface> emissive_instanced_material_;
};


class ProxyIdsVisualizerMeshProxyComponentManager : public MeshProxyComponentManager
{
public:
    ProxyIdsVisualizerMeshProxyComponentManager(AActor* owner) : MeshProxyComponentManager(owner) {}

protected:

    // ProxyComponentManager<...> interface

    void initializeImpl() override
    {
        MeshProxyComponentManager::initializeImpl();

        diffuse_material_           = TStrongObjectPtr<UMaterialInterface>(LoadObject<UMaterialInterface>(nullptr, Unreal::toTCharPtr("/SpContent/Materials/M_SpProxyId_Diffuse.M_SpProxyId_Diffuse")));
        diffuse_instanced_material_ = TStrongObjectPtr<UMaterialInterface>(LoadObject<UMaterialInterface>(nullptr, Unreal::toTCharPtr("/SpContent/Materials/M_SpProxyId_Diffuse_Instanced.M_SpProxyId_Diffuse_Instanced")));

        SP_ASSERT(diffuse_material_.Get());
        SP_ASSERT(diffuse_instanced_material_.Get());
    }

    void terminateImpl() override
    {
        diffuse_instanced_material_.Reset();
        diffuse_material_.Reset();

        MeshProxyComponentManager::terminateImpl();
    }

private:

    // MeshProxyComponentManager interface

    bool shouldProxyComponentBeHiddenInViewport(USceneComponent* non_proxy_component) const override { return false; }

    UMaterialInterface* createMaterialForProxyComponentMaterialSlot(uint32_t id) override
    {
        SP_ASSERT(diffuse_material_.Get());
        UMaterialInstanceDynamic* material = UMaterialInstanceDynamic::Create(diffuse_material_.Get(), getOwner());
        SP_ASSERT(material);
        FColor color = FColor::MakeRandomColor();
        material->SetVectorParameterValue("BaseColor", color);
        return material;
    }

    // M_SpProxyId_Diffuse_Instanced reads each instance's base color from a table in its per-instance custom data, with
    // one RGB color for each material slot at index 3*MaterialSlotIndex, so we fill the table with random colors.
    void initializeProxyComponentPerInstanceCustomData(UInstancedStaticMeshComponent* proxy_component, int num_material_slots) override
    {
        SP_ASSERT(proxy_component);
        bool mark_render_state_dirty = false;
        proxy_component->SetNumCustomDataFloats(3*num_material_slots);
        for (int i = 0; i < proxy_component->GetInstanceCount(); i++) {
            for (int j = 0; j < num_material_slots; j++) {
                FLinearColor color = FLinearColor(FColor::MakeRandomColor());
                proxy_component->SetCustomDataValue(i, 3*j + 0, color.R, mark_render_state_dirty);
                proxy_component->SetCustomDataValue(i, 3*j + 1, color.G, mark_render_state_dirty);
                proxy_component->SetCustomDataValue(i, 3*j + 2, color.B, mark_render_state_dirty);
            }
        }
    }

    UMaterialInterface* createPerInstanceMaterialForProxyComponentMaterialSlot(uint32_t initial_id, int material_slot_index) override
    {
        SP_ASSERT(diffuse_instanced_material_.Get());
        UMaterialInstanceDynamic* new_material = UMaterialInstanceDynamic::Create(diffuse_instanced_material_.Get(), getOwner());
        SP_ASSERT(new_material);
        new_material->SetScalarParameterValue("MaterialSlotIndex", static_cast<float>(material_slot_index));
        return new_material;
    }

    TStrongObjectPtr<UMaterialInterface> diffuse_material_;
    TStrongObjectPtr<UMaterialInterface> diffuse_instanced_material_;
};
