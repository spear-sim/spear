//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <Engine/EngineTypes.h>   // EEndPlayReason
#include <GameFramework/Actor.h>
#include <HAL/Platform.h>         // SPCORE_API
#include <UObject/ObjectMacros.h> // GENERATED_BODY, UCLASS, UFUNCTION, UPROPERTY
#include <UObject/ObjectPtr.h>    // TObjectPtr

#include "SpCore/Assert.h"
#include "SpCore/ProxyComponentManager.h"

#include "SpProxyComponentManager.generated.h"

class USpStableNameComponent;

//
// ASpProxyComponentManager is a UCLASS AActor that manages the lifecycle of a proxy component manager. It handles
// initialization, ticking, termination, and re-initialization across PIE transitions, and calls into the proxy
// component manager to do the actual work. Derived classes (e.g., ASpProxyMeshComponentManager) own the proxy component
// manager and return it from getProxyComponentManager().
//

UCLASS(Abstract, ClassGroup="SPEAR", HideCategories=(Actor, Collision, Cooking, DataLayers, HLOD, Input, LevelInstance, Navigation, Networking, Physics, Rendering, Replication, WorldPartition))
class SPCORE_API ASpProxyComponentManager : public AActor
{
    GENERATED_BODY()

public:
    ASpProxyComponentManager();
    ~ASpProxyComponentManager() override;

    //
    // AActor interface
    //

    void BeginPlay() override;
    void EndPlay(const EEndPlayReason::Type end_play_reason) override;
    void Tick(float delta_time) override;
    bool ShouldTickIfViewportsOnly() const override { return true; }

    UFUNCTION(BlueprintCallable, CallInEditor, Category="SPEAR")
    void Initialize();

    UFUNCTION(BlueprintCallable, CallInEditor, Category="SPEAR")
    void Terminate();

    // Update() incrementally creates proxy components for new non-proxy components, and destroys proxy components
    // whose non-proxy components have been destroyed or are no longer visible or allowed. If bUpdateProxyComponentsEveryTick
    // is true, this happens automatically every tick. Otherwise, call Update() after spawning or destroying actors.

    UFUNCTION(BlueprintCallable, CallInEditor, Category="SPEAR")
    void Update();

    // Rebuild() destroys and recreates all proxy components. Update() doesn't refresh proxy components whose non-proxy
    // components have changed (e.g., a new mesh or new materials), so call Rebuild() after making such changes. Note
    // that proxy IDs will be different after calling Rebuild(). Rebuild() unregisters all non-proxy components
    // immediately, ignoring the unregister delay, so after calling Rebuild(), flush enough frames to ensure that
    // rendered images no longer contain old IDs.

    UFUNCTION(BlueprintCallable, CallInEditor, Category="SPEAR")
    void Rebuild();

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    bool IsInitialized() const { return initialized_; }

protected:

    // Called from Initialize()
    virtual void initializeImpl();

    // Called from Terminate()
    virtual void terminateImpl();

    //
    // Called from initializeImpl(), terminateImpl(), Update(), Rebuild(), Tick(...), and derived classes (e.g.,
    // ASpProxyMeshComponentManager). Derived classes override these functions to return
    // their proxy component manager, typically with a more derived return type.
    //

    virtual ProxyComponentManagerBase* getProxyComponentManager() { SP_ASSERT(false); return nullptr; }
    virtual const ProxyComponentManagerBase* getProxyComponentManager() const { SP_ASSERT(false); return nullptr; }

private:

    UPROPERTY(VisibleAnywhere, Category="SPEAR")
    TObjectPtr<USpStableNameComponent> SpStableNameComponent = nullptr;

    UPROPERTY(VisibleAnywhere, Category="SPEAR")
    bool bIsInitialized = false;

    UPROPERTY(VisibleAnywhere, Category="SPEAR")
    bool bUpdateProxyComponentsEveryTick = true;

    bool request_reinitialize_ = false;
    bool initialized_ = false;
};
