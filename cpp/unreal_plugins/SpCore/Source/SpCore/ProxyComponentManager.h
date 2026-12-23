//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <stdint.h> // uint32_t, uint64_t

#include <map>
#include <ranges>  // std::views::filter, std::views::transform
#include <set>
#include <string>
#include <utility> // std::make_pair, std::move
#include <vector>

#include <Components/ActorComponent.h>
#include <Engine/World.h>
#include <GameFramework/Actor.h>
#include <UObject/WeakObjectPtrTemplates.h> // TWeakObjectPtr

#include "SpCore/Assert.h"
#include "SpCore/Config.h"
#include "SpCore/Log.h"
#include "SpCore/Std.h"
#include "SpCore/Unreal.h"
#include "SpCore/UnrealUtils.h"

class AActor;
class UActorComponent;
class UClass;
class UWorld;

//
// The proxy component system creates a "proxy" component for each eligible "non-proxy" component in a world (e.g.,
// each visible static mesh component), and keeps the proxy components in sync as non-proxy components are created,
// destroyed, shown, and hidden. Each proxy component can be rendered differently from its non-proxy component, e.g.,
// ASpProxyIdsComponentManager renders each proxy component with materials whose colors encode IDs, so a scene
// capture can render a segmentation image.
//
// The system is split into two layers. The UE layer consists of the following actors:
//
//     ASpProxyComponentManager
//         Handles the actor lifecycle (Initialize(), Terminate(), Update(), Rebuild(), ticking, and PIE transitions).
//
//     ASpProxyMeshComponentManager
//         Exposes mesh-specific functionality (e.g., segmentation ID descs, allow and ignore lists) to Python.
//
//     ASpProxyIdsComponentManager, ASpProxyIdsComponentManagerVisualizer
//         Choose a proxy strategy by owning a concrete ProxyMeshComponentManager subclass.
//
// The plain C++ layer consists of the following classes:
//
//     ProxyComponentManager<...>
//         Keeps track of which non-proxy components have proxy components, allocates non-proxy component IDs, and
//         delays unregistering non-proxy components until rendered images no longer refer to their proxy components.
//         This bookkeeping is independent of the component type, so it is written once here.
//
//     ProxyMeshComponentManager
//         Chooses which component types get proxies (e.g., UStaticMeshComponent, USplineMeshComponent,
//         USkeletalMeshComponent), decides which mesh components are eligible, and creates and configures proxy mesh
//         components.
//
//     ProxyIdsComponentManager, ProxyIdsComponentManagerVisualizer
//         Choose the material for each proxy component material slot.
//
// Keeping UE plumbing (UCLASS, UFUNCTION, ticking, PIE) in the actors and proxy logic in plain C++ classes keeps
// each layer focused, and lets the proxy logic use templates, which UCLASSes can't. ProxyComponentManager<...> uses
// CRTP rather than virtual functions so it can call derived class functions that are templated on the component type.
//
// ProxyComponentManager<TDerivedProxyComponentManager, TDerivedProxyComponentData> is a CRTP base class that
// manages the lifecycle of proxy components. It is not possible to enforce this contract using a concept in
// our current CRTP design, so we can only enforce using a comment.
//
// TDerivedProxyComponentManager must provide:
//     static void forEachNonProxyComponentType(const TFunc& func)
//     bool shouldCreateProxiesForComponent(TComponent* non_proxy_component)
//     bool shouldDestroyProxiesForComponent(TComponent* non_proxy_component)
//     TDerivedProxyComponentData createProxyComponents(uint32_t non_proxy_component_id, TComponent* non_proxy_component)
//     void destroyProxyComponents<TComponent>(uint32_t non_proxy_component_id, TDerivedProxyComponentData* proxy_component_data)
//     void flushProxyComponents(TDerivedProxyComponentData* proxy_component_data)
//     UWorld* getWorld()
//     AActor* getOwner()
//
// ProxyComponentManager<...> only tracks the lifecycle of non-proxy components. TDerivedProxyComponentManager is
// responsible for everything to do with proxy components, and stores whatever it needs (e.g., pointers to proxy
// components, proxy IDs) in TDerivedProxyComponentData. So TDerivedProxyComponentManager can create one or more
// proxy components for each non-proxy component, without ProxyComponentManager<...> needing to know.
//
// createProxyComponents(...) creates and configures proxy components for a non-proxy component, and allocates any
// proxy IDs. Each proxy component must be owned by getOwner(), and must have a name that contains
// getProxyComponentNamePrefix(), so it can be distinguished from non-proxy components (getProxyComponentLongNamePrefix(...)
// returns a suitable prefix). Each proxy component must also be transient, so it isn't saved into a map, and isn't
// duplicated from the editor world into a PIE world, see AActor::Serialize(...) in
// Engine/Source/Runtime/Engine/Private/Actor.cpp.
//
// destroyProxyComponents(...) destroys proxy components and invalidates their proxy IDs, but doesn't free their
// proxy IDs, because rendered images might still contain them. flushProxyComponents(...) is called later, after
// unregister_delay_frames_ updates, and frees proxy IDs.
//
// ProxyComponentManagerBase is a non-template interface for ProxyComponentManager<...>, so that
// ASpProxyComponentManager::getProxyComponentManager() can return a common type, and ASpProxyComponentManager can call
// initialize(), terminate(), update(), and rebuild() through it.
//

class ProxyComponentManagerBase
{
public:
    virtual ~ProxyComponentManagerBase() = default;

    // Called from ASpProxyComponentManager::initializeImpl() and ASpProxyComponentManager::terminateImpl().
    virtual void initialize() = 0;
    virtual void terminate() = 0;

    // Called from ASpProxyComponentManager::Tick(...) and ASpProxyComponentManager::Update(). Incrementally creates
    // proxy components for new non-proxy components, and destroys proxy components whose non-proxy components have
    // been destroyed or are no longer eligible.
    virtual void update() = 0;

    // Called from ASpProxyComponentManager::Rebuild(). Destroys and recreates all proxy components.
    virtual void rebuild() = 0;
};

template <typename TDerivedProxyComponentManager, typename TDerivedProxyComponentData>
class ProxyComponentManager : public ProxyComponentManagerBase
{
private:

    // Only TDerivedProxyComponentManager can construct this class. This guarantees that the static_cast in getPtr() is
    // valid, e.g., it prevents class B from mistakenly deriving from ProxyComponentManager<A, ...>.
    friend TDerivedProxyComponentManager;
    ProxyComponentManager() = default;

public:
    struct NonProxyComponentDesc
    {
        uint32_t id_ = 0;
        std::string name_;
        TWeakObjectPtr<UActorComponent> component_;
        TDerivedProxyComponentData proxy_component_data_;
        int unregister_frame_counter_ = -1;
    };

    //
    // ProxyComponentManagerBase interface. Called from ASpProxyComponentManager.
    //

    void initialize() override
    {
        SP_ASSERT(!isInitialized());
        SP_ASSERT(valid_non_proxy_component_descs_.empty());
        SP_ASSERT(invalid_non_proxy_component_descs_.empty());
        SP_ASSERT(non_proxy_component_ids_.empty());
        SP_ASSERT(non_proxy_component_id_initial_guess_ == 1);
        SP_ASSERT(unregister_delay_frames_ == s_default_unregister_delay_frames_);

        // We set initialized_ before calling into TDerivedProxyComponentManager, because derived classes assert that
        // we're initialized in all of their functions, including the ones we call while initializing.
        initialized_ = true;

        std::map<UClass*, std::vector<UActorComponent*>> non_proxy_components = getNonProxyComponentsForAllTypes();

        initializeImpl();
        initializeNonProxyComponentClassesForAllTypes();
        requestCreateProxyComponentsAndRegisterNonProxyComponentsForAllTypes(non_proxy_components);
    }

    void terminate() override
    {
        SP_ASSERT(isInitialized());

        unregisterNonProxyComponentsAndDestroyProxyComponentsForAllTypes();
        terminateNonProxyComponentClassesForAllTypes();
        terminateImpl();

        SP_ASSERT(valid_non_proxy_component_descs_.empty());
        SP_ASSERT(invalid_non_proxy_component_descs_.empty());
        SP_ASSERT(non_proxy_component_ids_.empty());

        non_proxy_component_id_initial_guess_ = 1;
        unregister_delay_frames_ = s_default_unregister_delay_frames_;

        initialized_ = false;
    }

    void update() override
    {
        SP_ASSERT(isInitialized());

        std::map<UClass*, std::vector<UActorComponent*>> non_proxy_components = getNonProxyComponentsForAllTypes();

        requestUnregisterNonProxyComponentsAndDestroyProxyComponentsForAllTypes(non_proxy_components); // incremental update
        requestCreateProxyComponentsAndRegisterNonProxyComponentsForAllTypes(non_proxy_components);
    }

    void rebuild() override
    {
        SP_ASSERT(isInitialized());

        std::map<UClass*, std::vector<UActorComponent*>> non_proxy_components = getNonProxyComponentsForAllTypes();

        unregisterNonProxyComponentsAndDestroyProxyComponentsForAllTypes(); // full update
        requestCreateProxyComponentsAndRegisterNonProxyComponentsForAllTypes(non_proxy_components);
    }

    //
    // Rendering can be buffered, so a rendered image might contain proxy IDs from proxy components that have already
    // been destroyed. So we delay unregistering non-proxy components for unregister_delay_frames_ updates, so the proxy
    // IDs of their proxy components remain valid for the images rendered while they were alive. If rendering is
    // single-buffered, this can be set to 0. Called from derived actor classes (e.g., ASpProxyMeshComponentManager::GetUnregisterDelayFrames()
    // and ASpProxyMeshComponentManager::SetUnregisterDelayFrames(...)).
    //

    int getUnregisterDelayFrames() const { SP_ASSERT(isInitialized()); return unregister_delay_frames_; }
    void setUnregisterDelayFrames(int value) { SP_ASSERT(isInitialized()); SP_ASSERT(value >= 0); unregister_delay_frames_ = value; }

protected:

    // Called from derived classes, which assert that we're initialized in all of their public and protected functions.
    bool isInitialized() const { return initialized_; }

    //
    // Called from initialize() and terminate(). Derived classes override these functions to set up and tear down their
    // own state. initializeImpl() is called before any proxy components are created, and terminateImpl() is called
    // after all proxy components have been destroyed.
    //

    virtual void initializeImpl() { SP_ASSERT(isInitialized()); }
    virtual void terminateImpl() { SP_ASSERT(isInitialized()); }

    //
    // Called from createProxyComponents(...) to get a unique proxy component name for a
    // non-proxy component. If TDerivedProxyComponentManager creates multiple proxy components for a non-proxy
    // component, then it must make each name unique, e.g., by appending a suffix.
    //

    std::string getProxyComponentLongNamePrefix(UActorComponent* non_proxy_component) const
    {
        SP_ASSERT(isInitialized());
        return getProxyComponentNamePrefix() + getManagerName() + "_" + Std::toStringFromPtr(non_proxy_component) + "__";
    }

    //
    // Called from getNonProxyComponentId() to allocate non-proxy component IDs, and from derived classes to allocate
    // their own IDs (e.g., ProxyMeshComponentManager allocates an ID for each proxy component material slot).
    //

    static uint32_t getId(uint32_t initial_guess_id = 1, const std::set<uint32_t>& already_allocated_ids = {}, uint32_t max_id = 0x00ffffff)
    {
        return getContiguousIds(1, initial_guess_id, already_allocated_ids, max_id);
    }

    // Returns the initial ID in a block of num_ids contiguous IDs that are not in already_allocated_ids. Searches from
    // initial_guess_id to max_id, and then wraps around and searches from 1. Called from getId(...), and from derived
    // classes that need contiguous IDs (e.g., ProxyMeshComponentManager allocates a contiguous block of IDs for the
    // instances in each instanced static mesh material slot).
    static uint32_t getContiguousIds(uint32_t num_ids, uint32_t initial_guess_id = 1, const std::set<uint32_t>& already_allocated_ids = {}, uint32_t max_id = 0x00ffffff)
    {
        SP_ASSERT(num_ids >= 1);
        SP_ASSERT(initial_guess_id >= 1);
        SP_ASSERT(max_id >= 1);

        // We use 64-bit integers for candidate IDs so we don't need to worry about overflow when computing the final ID
        // in a candidate block.
        std::vector<uint64_t> search_start_ids = {initial_guess_id, 1};
        for (auto search_start_id : search_start_ids) {
            uint64_t candidate_block_initial_id = search_start_id;
            uint64_t candidate_block_final_id   = candidate_block_initial_id + num_ids - 1;
            while (candidate_block_final_id <= max_id) {
                // std::set is sorted, so lower_bound(...) efficiently returns the smallest allocated ID that is >= candidate_block_initial_id.
                // If there is no such ID, or if it is beyond the end of the candidate block, then the candidate block
                // is free. Otherwise, the next candidate block starts just after the allocated ID.
                auto itr = already_allocated_ids.lower_bound(static_cast<uint32_t>(candidate_block_initial_id));
                if (itr == already_allocated_ids.end() || *itr > candidate_block_final_id) {
                    return static_cast<uint32_t>(candidate_block_initial_id);
                }
                candidate_block_initial_id = static_cast<uint64_t>(*itr) + 1;
                candidate_block_final_id   = candidate_block_initial_id + num_ids - 1;
            }
        }

        SP_ASSERT(false);
        return 0;
    }

private:

    //
    // Called from initialize(), terminate(), update(), and rebuild(). Each *ForAllTypes() function calls the
    // corresponding lifecycle function below for each non-proxy component type, see TDerivedProxyComponentManager::forEachNonProxyComponentType(...).
    //

    // Called from initialize(), update(), and rebuild()
    std::map<UClass*, std::vector<UActorComponent*>> getNonProxyComponentsForAllTypes() const
    {
        // We only support exact class matches, because derived classes (e.g., instanced foliage) can store their
        // geometry in derived-only data structures that aren't visible to the base class, so creating a proxy for them
        // using the base class interface isn't meaningful.
        std::map<UClass*, std::vector<UActorComponent*>> non_proxy_components;
        TDerivedProxyComponentManager::forEachNonProxyComponentType([&non_proxy_components]<CComponent TComponent>() {
            Std::insert(non_proxy_components, TComponent::StaticClass(), std::vector<UActorComponent*>());
        });

        std::vector<AActor*> actors = UnrealUtils::findActors(getPtr()->getWorld());
        for (auto actor : actors) {
            for (auto component : UnrealUtils::getComponents(actor)) {
                if (!Std::contains(Unreal::getUnrealName(component), getProxyComponentNamePrefix())) {
                    if (Std::containsKey(non_proxy_components, component->GetClass())) {
                        non_proxy_components.at(component->GetClass()).push_back(component);
                    }
                }
            }
        }

        return non_proxy_components;
    }

    // Called from initialize()
    void initializeNonProxyComponentClassesForAllTypes()
    {
        TDerivedProxyComponentManager::forEachNonProxyComponentType([this]<CComponent TComponent>() {
            initializeNonProxyComponentClass<TComponent>();
        });
    }

    // Called from terminate()
    void terminateNonProxyComponentClassesForAllTypes()
    {
        TDerivedProxyComponentManager::forEachNonProxyComponentType([this]<CComponent TComponent>() {
            terminateNonProxyComponentClass<TComponent>();
        });
    }

    // Called from initialize(), update(), and rebuild()
    void requestCreateProxyComponentsAndRegisterNonProxyComponentsForAllTypes(const std::map<UClass*, std::vector<UActorComponent*>>& non_proxy_components)
    {
        TDerivedProxyComponentManager::forEachNonProxyComponentType([this, &non_proxy_components]<CComponent TComponent>() {
            requestCreateProxyComponentsAndRegisterNonProxyComponents<TComponent>(non_proxy_components.at(TComponent::StaticClass()));
        });
    }

    // Called from update()
    void requestUnregisterNonProxyComponentsAndDestroyProxyComponentsForAllTypes(const std::map<UClass*, std::vector<UActorComponent*>>& non_proxy_components)
    {
        TDerivedProxyComponentManager::forEachNonProxyComponentType([this, &non_proxy_components]<CComponent TComponent>() {
            requestUnregisterNonProxyComponentsAndDestroyProxyComponents<TComponent>(non_proxy_components.at(TComponent::StaticClass()));
        });
    }

    // Called from terminate() and rebuild()
    void unregisterNonProxyComponentsAndDestroyProxyComponentsForAllTypes()
    {
        TDerivedProxyComponentManager::forEachNonProxyComponentType([this]<CComponent TComponent>() {
            unregisterNonProxyComponentsAndDestroyProxyComponents<TComponent>();
        });
    }

    //
    // Lifecycle functions. Called from the *ForAllTypes() functions above for each non-proxy component type. initializeNonProxyComponentClass<TComponent>()
    // and terminateNonProxyComponentClass<TComponent>() add and remove bookkeeping for a non-proxy component type. The
    // request*() functions incrementally register and unregister non-proxy components, and create and destroy their
    // proxy components, to keep them in sync with the non-proxy components in the world. unregisterNonProxyComponentsAndDestroyProxyComponents<TComponent>()
    // unregisters all non-proxy components and destroys all proxy components immediately.
    //

    // Called from initializeNonProxyComponentClassesForAllTypes()
    template <CComponent TComponent>
    void initializeNonProxyComponentClass()
    {
        SP_ASSERT(!Std::containsKey(valid_non_proxy_component_descs_, TComponent::StaticClass()));
        SP_ASSERT(!Std::containsKey(invalid_non_proxy_component_descs_, TComponent::StaticClass()));
        Std::insert(valid_non_proxy_component_descs_, TComponent::StaticClass(), std::map<std::string, NonProxyComponentDesc>());
        Std::insert(invalid_non_proxy_component_descs_, TComponent::StaticClass(), std::map<uint32_t, NonProxyComponentDesc>());
    }

    // Called from terminateNonProxyComponentClassesForAllTypes()
    template <CComponent TComponent>
    void terminateNonProxyComponentClass()
    {
        SP_ASSERT(Std::containsKey(valid_non_proxy_component_descs_, TComponent::StaticClass()));
        SP_ASSERT(Std::containsKey(invalid_non_proxy_component_descs_, TComponent::StaticClass()));
        SP_ASSERT(valid_non_proxy_component_descs_.at(TComponent::StaticClass()).empty());
        SP_ASSERT(invalid_non_proxy_component_descs_.at(TComponent::StaticClass()).empty());
        Std::remove(valid_non_proxy_component_descs_, TComponent::StaticClass());
        Std::remove(invalid_non_proxy_component_descs_, TComponent::StaticClass());
    }

    // Called from requestCreateProxyComponentsAndRegisterNonProxyComponentsForAllTypes(...)
    template <CComponent TComponent>
    void requestCreateProxyComponentsAndRegisterNonProxyComponents(const std::vector<UActorComponent*>& non_proxy_components)
    {
        // We know from the call site that all non-proxy components are valid, of type TComponent (not a derived type), and are not proxy components.
        SP_ASSERT(Std::all(
            non_proxy_components |
            std::views::transform([this](auto non_proxy_component) {
                return
                    Unreal::isValid(non_proxy_component) &&
                    non_proxy_component->GetClass() == TComponent::StaticClass() &&
                    !Std::contains(Unreal::getUnrealName(non_proxy_component), getProxyComponentNamePrefix()); })));

        // We know from the call site that we have valid NonProxyComponentDescs for the type TComponent.
        SP_ASSERT(Std::containsKey(valid_non_proxy_component_descs_, TComponent::StaticClass()));

        // Get valid NonProxyComponentDescs for the type TComponent.
        std::map<std::string, NonProxyComponentDesc>& valid_non_proxy_component_descs = valid_non_proxy_component_descs_.at(TComponent::StaticClass());

        // Find non-proxy components to create proxy components for: present in the world, TDerivedProxyComponentManager thinks proxy components should be created, not yet registered.
        auto non_proxy_components_to_create_proxies_for = Std::toMap<std::string, TComponent*>(
            non_proxy_components |
            std::views::transform([](auto non_proxy_component) { return static_cast<TComponent*>(non_proxy_component); }) |
            std::views::filter([this](auto non_proxy_component) { return getPtr()->shouldCreateProxiesForComponent(non_proxy_component); }) |
            std::views::transform([this](auto non_proxy_component) { return std::make_pair(getLongComponentName(getPtr()->getWorld(), non_proxy_component), non_proxy_component); }) |
            std::views::filter([&valid_non_proxy_component_descs](const auto& pair) {
                const auto& [non_proxy_component_name, non_proxy_component] = pair; return !Std::containsKey(valid_non_proxy_component_descs, non_proxy_component_name); }));

        // Create proxy components and register non-proxy components. This adds their descs to valid_non_proxy_component_descs_.
        createProxyComponentsAndRegisterNonProxyComponentsImpl(non_proxy_components_to_create_proxies_for);
    }

    // Called from requestUnregisterNonProxyComponentsAndDestroyProxyComponentsForAllTypes(...)
    template <CComponent TComponent>
    void requestUnregisterNonProxyComponentsAndDestroyProxyComponents(const std::vector<UActorComponent*>& non_proxy_components)
    {
        // We know from the call site that all non-proxy components are valid, of type TComponent (not a derived type), and are not proxy components.
        SP_ASSERT(Std::all(
            non_proxy_components |
            std::views::transform([this](auto non_proxy_component) {
                return
                    Unreal::isValid(non_proxy_component) &&
                    non_proxy_component->GetClass() == TComponent::StaticClass() &&
                    !Std::contains(Unreal::getUnrealName(non_proxy_component), getProxyComponentNamePrefix()); })));

        // We know from the call site that we have valid and invalid NonProxyComponentDescs for the type TComponent.
        SP_ASSERT(Std::containsKey(valid_non_proxy_component_descs_, TComponent::StaticClass()));
        SP_ASSERT(Std::containsKey(invalid_non_proxy_component_descs_, TComponent::StaticClass()));

        // Get valid and invalid NonProxyComponentDescs for the type TComponent.
        std::map<std::string, NonProxyComponentDesc>& valid_non_proxy_component_descs = valid_non_proxy_component_descs_.at(TComponent::StaticClass());
        std::map<uint32_t, NonProxyComponentDesc>& invalid_non_proxy_component_descs  = invalid_non_proxy_component_descs_.at(TComponent::StaticClass());

        // Decrement frame counters for invalid non-proxy components.
        decrementFrameCountersForInvalidNonProxyComponentsImpl<TComponent>();

        // Find invalid non-proxy components to unregister: frame counter has reached zero.
        auto non_proxy_component_ids_to_unregister = Std::toVector<uint32_t>(
            invalid_non_proxy_component_descs |
            std::views::filter([](const auto& pair) {
                const auto& [invalid_non_proxy_component_id, invalid_non_proxy_component_desc] = pair; return invalid_non_proxy_component_desc.unregister_frame_counter_ == 0; }) |
            std::views::transform([](const auto& pair) {
                const auto& [invalid_non_proxy_component_id, invalid_non_proxy_component_desc] = pair; return invalid_non_proxy_component_id; }));

        // Unregister non-proxy components. This removes their descs from invalid_non_proxy_component_descs_.
        unregisterNonProxyComponentsImpl<TComponent>(non_proxy_component_ids_to_unregister);

        // Find all non-proxy components present in the world.
        auto non_proxy_components_in_world = Std::toMap<std::string, TComponent*>(
            non_proxy_components |
            std::views::transform([](auto non_proxy_component) { return static_cast<TComponent*>(non_proxy_component); }) |
            std::views::transform([this](auto non_proxy_component) { return std::make_pair(getLongComponentName(getPtr()->getWorld(), non_proxy_component), non_proxy_component); }));

        // Find valid non-proxy components to destroy proxy components for.
        std::vector<std::string> non_proxy_component_names_to_destroy_proxies_for;
        for (auto& [valid_non_proxy_component_name, valid_non_proxy_component_desc] : valid_non_proxy_component_descs) {
            if (!Std::containsKey(non_proxy_components_in_world, valid_non_proxy_component_name)) {
                non_proxy_component_names_to_destroy_proxies_for.push_back(valid_non_proxy_component_name);         // if the non-proxy component is missing from the world, then destroy
            } else {
                UActorComponent* non_proxy_component = Unreal::toPtr(valid_non_proxy_component_desc.component_);
                if (!non_proxy_component) {
                    non_proxy_component_names_to_destroy_proxies_for.push_back(valid_non_proxy_component_name);     // if the non-proxy component is invalid, then destroy
                } else {
                    SP_ASSERT(non_proxy_component->GetClass() == TComponent::StaticClass());                        // if the non-proxy component is valid, then it must be of type TComponent because we static_cast below
                    if (getPtr()->shouldDestroyProxiesForComponent(static_cast<TComponent*>(non_proxy_component))) {
                        non_proxy_component_names_to_destroy_proxies_for.push_back(valid_non_proxy_component_name); // if TDerivedProxyComponentManager thinks proxy components should be destroyed, then destroy
                    }
                }
            }
        }

        // Destroy proxy components and invalidate non-proxy components. This moves their descs from valid_non_proxy_component_descs_ to invalid_non_proxy_component_descs_.
        destroyProxyComponentsAndInvalidateNonProxyComponentsImpl<TComponent>(non_proxy_component_names_to_destroy_proxies_for);
    }

    // Called from unregisterNonProxyComponentsAndDestroyProxyComponentsForAllTypes()
    template <CComponent TComponent>
    void unregisterNonProxyComponentsAndDestroyProxyComponents()
    {
        // Despite the name, we destroy proxy components first and unregister non-proxy components second. This way, we
        // can reuse destroyProxyComponentsAndInvalidateNonProxyComponentsImpl<TComponent>(...) to move every desc into invalid_non_proxy_component_descs_,
        // and then reuse unregisterNonProxyComponentsImpl<TComponent>(...) to unregister every invalid non-proxy
        // component immediately, without waiting for unregister_delay_frames_ updates. Unregistering first wouldn't
        // make sense, because unregistering calls TDerivedProxyComponentManager::flushProxyComponents(...), which frees
        // proxy IDs, and proxy IDs must remain allocated until their proxy components have been destroyed.

        // We know from the call site that we have valid and invalid NonProxyComponentDescs for the type TComponent.
        SP_ASSERT(Std::containsKey(valid_non_proxy_component_descs_, TComponent::StaticClass()));
        SP_ASSERT(Std::containsKey(invalid_non_proxy_component_descs_, TComponent::StaticClass()));

        // Get valid and invalid NonProxyComponentDescs for the type TComponent.
        std::map<std::string, NonProxyComponentDesc>& valid_non_proxy_component_descs = valid_non_proxy_component_descs_.at(TComponent::StaticClass());
        std::map<uint32_t, NonProxyComponentDesc>& invalid_non_proxy_component_descs  = invalid_non_proxy_component_descs_.at(TComponent::StaticClass());

        // Find valid non-proxy components to destroy proxy components for: all.
        auto non_proxy_component_names_to_destroy_proxies_for = Std::toVector<std::string>(
            valid_non_proxy_component_descs |
            std::views::transform([](const auto& pair) { const auto& [valid_non_proxy_component_name, valid_non_proxy_component_desc] = pair; return valid_non_proxy_component_name; }));

        // Destroy proxy components and invalidate non-proxy components. This moves their descs from valid_non_proxy_component_descs_ to invalid_non_proxy_component_descs_.
        destroyProxyComponentsAndInvalidateNonProxyComponentsImpl<TComponent>(non_proxy_component_names_to_destroy_proxies_for);

        // All non-proxy components should be invalid at this point.
        SP_ASSERT(valid_non_proxy_component_descs.empty());

        // Find invalid non-proxy components to unregister: all.
        auto non_proxy_component_ids_to_unregister = Std::toVector<uint32_t>(
            invalid_non_proxy_component_descs |
            std::views::transform([](const auto& pair) { const auto& [invalid_non_proxy_component_id, invalid_non_proxy_component_desc] = pair; return invalid_non_proxy_component_id; }));

        // Unregister non-proxy components. This removes their descs from invalid_non_proxy_component_descs_.
        unregisterNonProxyComponentsImpl<TComponent>(non_proxy_component_ids_to_unregister);

        // All non-proxy components should be unregistered at this point.
        SP_ASSERT(invalid_non_proxy_component_descs.empty());
    }

    //
    // Helper functions for the lifecycle functions above. Each function takes non-proxy components or non-proxy
    // component IDs that have already been selected by the caller, performs one lifecycle step on each of them by
    // calling into TDerivedProxyComponentManager through getPtr(), and updates our bookkeeping. The exception is decrementFrameCountersForInvalidNonProxyComponentsImpl<TComponent>(),
    // which decrements the frame counter of every invalid non-proxy component, and doesn't call into TDerivedProxyComponentManager.
    //

    template <CComponent TComponent>
    void createProxyComponentsAndRegisterNonProxyComponentsImpl(const std::map<std::string, TComponent*>& non_proxy_components)
    {
        std::map<std::string, NonProxyComponentDesc>& valid_non_proxy_component_descs = valid_non_proxy_component_descs_.at(TComponent::StaticClass());

        for (auto& [non_proxy_component_name, non_proxy_component] : non_proxy_components) {
            if (Config::get<bool>("SP_CORE.PROXY_COMPONENT_MANAGER.VERBOSE")) {
                SP_LOG("Creating proxy components for non-proxy component:");
                for (auto& token : Std::tokenize(non_proxy_component_name, ":")) {
                    SP_LOG("    ", token);
                }
            }

            SP_ASSERT(!Std::containsKey(valid_non_proxy_component_descs, non_proxy_component_name));

            uint32_t non_proxy_component_id = getNonProxyComponentId();
            SP_ASSERT(!non_proxy_component_ids_.contains(non_proxy_component_id));

            NonProxyComponentDesc non_proxy_component_desc;
            non_proxy_component_desc.id_                   = non_proxy_component_id;
            non_proxy_component_desc.name_                 = non_proxy_component_name;
            non_proxy_component_desc.component_            = non_proxy_component;
            non_proxy_component_desc.proxy_component_data_ = getPtr()->createProxyComponents(non_proxy_component_id, non_proxy_component);

            Std::insert(non_proxy_component_ids_, non_proxy_component_id);
            Std::insert(valid_non_proxy_component_descs, non_proxy_component_name, std::move(non_proxy_component_desc));
        }
    }

    template <CComponent TComponent>
    void decrementFrameCountersForInvalidNonProxyComponentsImpl()
    {
        std::map<uint32_t, NonProxyComponentDesc>& invalid_non_proxy_component_descs = invalid_non_proxy_component_descs_.at(TComponent::StaticClass());

        for (auto& [invalid_non_proxy_component_id, invalid_non_proxy_component_desc] : invalid_non_proxy_component_descs) {
            SP_ASSERT(invalid_non_proxy_component_desc.unregister_frame_counter_ >= 1);
            invalid_non_proxy_component_desc.unregister_frame_counter_--;
        }
    }

    template <CComponent TComponent>
    void destroyProxyComponentsAndInvalidateNonProxyComponentsImpl(const std::vector<std::string>& non_proxy_component_names)
    {
        std::map<std::string, NonProxyComponentDesc>& valid_non_proxy_component_descs = valid_non_proxy_component_descs_.at(TComponent::StaticClass());
        std::map<uint32_t, NonProxyComponentDesc>& invalid_non_proxy_component_descs  = invalid_non_proxy_component_descs_.at(TComponent::StaticClass());

        for (auto& non_proxy_component_name : non_proxy_component_names) {
            if (Config::get<bool>("SP_CORE.PROXY_COMPONENT_MANAGER.VERBOSE")) {
                SP_LOG("Destroying proxy components for non-proxy component:");
                for (auto& token : Std::tokenize(non_proxy_component_name, ":")) {
                    SP_LOG("    ", token);
                }
            }

            SP_ASSERT(Std::containsKey(valid_non_proxy_component_descs, non_proxy_component_name));

            // We move the non-proxy component desc out of valid_non_proxy_component_descs_ and into invalid_non_proxy_component_descs_.
            // This way, if a non-proxy component is removed and then re-added (e.g., if it is hidden and then shown
            // again), new proxy components can be created for it immediately, without needing to wait for it to be
            // unregistered.
            NonProxyComponentDesc non_proxy_component_desc = std::move(valid_non_proxy_component_descs.at(non_proxy_component_name));
            Std::remove(valid_non_proxy_component_descs, non_proxy_component_name);

            non_proxy_component_desc.unregister_frame_counter_ = unregister_delay_frames_;
            non_proxy_component_desc.component_                = nullptr;

            // TComponent can't be deduced from the arguments, because the non-proxy component might already be destroyed.
            getPtr()->template destroyProxyComponents<TComponent>(non_proxy_component_desc.id_, &non_proxy_component_desc.proxy_component_data_);

            uint32_t non_proxy_component_id = non_proxy_component_desc.id_;
            Std::insert(invalid_non_proxy_component_descs, non_proxy_component_id, std::move(non_proxy_component_desc));

            // If unregister_delay_frames_ is 0, then there is no need to delay unregistering, e.g., because rendering
            // is single-buffered, so we unregister immediately.
            if (unregister_delay_frames_ == 0) {
                unregisterNonProxyComponentsImpl<TComponent>({non_proxy_component_id});
            }
        }
    }

    template <CComponent TComponent>
    void unregisterNonProxyComponentsImpl(const std::vector<uint32_t>& invalid_non_proxy_component_ids)
    {
        std::map<uint32_t, NonProxyComponentDesc>& invalid_non_proxy_component_descs = invalid_non_proxy_component_descs_.at(TComponent::StaticClass());

        for (auto invalid_non_proxy_component_id : invalid_non_proxy_component_ids) {
            SP_ASSERT(non_proxy_component_ids_.contains(invalid_non_proxy_component_id));
            SP_ASSERT(Std::containsKey(invalid_non_proxy_component_descs, invalid_non_proxy_component_id));

            NonProxyComponentDesc invalid_non_proxy_component_desc = std::move(invalid_non_proxy_component_descs.at(invalid_non_proxy_component_id));

            if (Config::get<bool>("SP_CORE.PROXY_COMPONENT_MANAGER.VERBOSE")) {
                SP_LOG("Unregistering non-proxy component:");
                for (auto& token : Std::tokenize(invalid_non_proxy_component_desc.name_, ":")) {
                    SP_LOG("    ", token);
                }
            }

            getPtr()->flushProxyComponents(&invalid_non_proxy_component_desc.proxy_component_data_);

            Std::remove(non_proxy_component_ids_, invalid_non_proxy_component_id);
            Std::remove(invalid_non_proxy_component_descs, invalid_non_proxy_component_id);
        }
    }

    std::string getManagerName() const
    {
        AActor* actor = getPtr()->getOwner();
        SP_ASSERT(actor);
        return Unreal::getUnrealName(actor);
    }

    uint32_t getNonProxyComponentId()
    {
        uint32_t non_proxy_component_id = getId(non_proxy_component_id_initial_guess_, non_proxy_component_ids_);
        non_proxy_component_id_initial_guess_ = non_proxy_component_id + 1;
        return non_proxy_component_id;
    }

    TDerivedProxyComponentManager* getPtr() { return static_cast<TDerivedProxyComponentManager*>(this); }
    const TDerivedProxyComponentManager* getPtr() const { return static_cast<const TDerivedProxyComponentManager*>(this); }

    // Proxy component names begin with this prefix, so they can be distinguished from non-proxy components. Called from
    // getNonProxyComponentsForAllTypes(), requestCreateProxyComponentsAndRegisterNonProxyComponents<TComponent>(...),
    // requestUnregisterNonProxyComponentsAndDestroyProxyComponents<TComponent>(...), and getProxyComponentLongNamePrefix(...).
    static std::string getProxyComponentNamePrefix() { return "__SP_PROXY_COMPONENT__"; }

    static std::string getLongComponentName(const UWorld* world, const UActorComponent* component)
    {
        SP_ASSERT(world);
        SP_ASSERT(component);

        bool include_actor_stable_name = true;
        bool include_actor_unreal_id = true;
        std::string actor_and_component_name = UnrealUtils::getStableName(component, include_actor_stable_name, include_actor_unreal_id);

        return Unreal::toStdString(world->GetPathName()) + ":" + actor_and_component_name + ":" + Std::toString(component->GetUniqueID()) + ":" + Std::toStringFromPtr(component);
    }

    // Valid descs are keyed by non-proxy component name, because we need to query them by name when comparing against
    // the non-proxy components in the world. Invalid descs are keyed by non-proxy component ID, because names aren't
    // unique among invalid descs, e.g., if a non-proxy component is hidden, shown, and hidden again within unregister_delay_frames_
    // updates, and any invalid desc has already been assigned an ID which we can use for querying.
    std::map<UClass*, std::map<std::string, NonProxyComponentDesc>> valid_non_proxy_component_descs_;
    std::map<UClass*, std::map<uint32_t, NonProxyComponentDesc>> invalid_non_proxy_component_descs_;
    std::set<uint32_t> non_proxy_component_ids_;

    uint32_t non_proxy_component_id_initial_guess_ = 1;

    inline static constexpr int s_default_unregister_delay_frames_ = 3;
    int unregister_delay_frames_ = s_default_unregister_delay_frames_;

    bool initialized_ = false;
};
