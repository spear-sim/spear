//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <memory> // std::unique_ptr

#if WITH_EDITOR // defined in an auto-generated header
    #include <utility> // std::move, std::pair
    #include <vector>

    #include <Containers/UnrealString.h>        // FString
    #include <Delegates/IDelegateInstance.h>    // FDelegateHandle
    #include <Editor.h>                         // EditorUtilities, FEditorDelegates, GEditor
    #include <EditorActorFolders.h>             // FActorFolders
    #include <Engine/World.h>
    #include <Folder.h>                         // FFolder
    #include <GameFramework/Actor.h>
    #include <HAL/Platform.h>                   // TCHAR, TEXT, uint32
    #include <ILevelEditor.h>
    #include <ISceneOutliner.h>
    #include <LevelEditor.h>                    // FLevelEditorModule
    #include <Misc/Crc.h>                       // FCrc
    #include <Misc/PackageName.h>               // FPackageName
    #include <Misc/Paths.h>                     // FPaths
    #include <Modules/ModuleManager.h>
    #include <SceneOutlinerStandaloneTypes.h>   // FSceneOutlinerTreeItemID
    #include <SSceneOutliner.h>
    #include <Templates/SharedPointer.h>        // TSharedPtr, TWeakPtr
    #include <UObject/NameTypes.h>              // FName
    #include <UObject/Package.h>                // UPackage
    #include <UObject/WeakObjectPtrTemplates.h> // TWeakObjectPtr
#endif

#include "SpCore/Assert.h"
#include "SpCore/Log.h"
#include "SpCore/UnrealUtils.h"

#include "SpServices/Service.h"

class EditorSceneOutlinerService : public Service
{
public:
    EditorSceneOutlinerService()
    {
        SP_LOG_CURRENT_FUNCTION();

        #if WITH_EDITOR // defined in an auto-generated header
            pre_begin_pie_handle_ = FEditorDelegates::PreBeginPIE.AddRaw(this, &EditorSceneOutlinerService::preBeginPIEHandler);
            end_pie_handle_ = FEditorDelegates::EndPIE.AddRaw(this, &EditorSceneOutlinerService::endPIEHandler);
            map_opened_handle_ = FEditorDelegates::OnMapOpened.AddRaw(this, &EditorSceneOutlinerService::mapOpenedHandler);
        #endif
    }

    ~EditorSceneOutlinerService() override
    {
        SP_LOG_CURRENT_FUNCTION();

        #if WITH_EDITOR // defined in an auto-generated header
            FEditorDelegates::PreBeginPIE.Remove(pre_begin_pie_handle_);
            FEditorDelegates::EndPIE.Remove(end_pie_handle_);
            FEditorDelegates::OnMapOpened.Remove(map_opened_handle_);
            pre_begin_pie_handle_.Reset();
            end_pie_handle_.Reset();
            map_opened_handle_.Reset();
        #endif
    }

    static std::unique_ptr<EditorSceneOutlinerService> create();

protected:
    void beginFrame() override
    {
        Service::beginFrame();

        #if WITH_EDITOR // defined in an auto-generated header
            applyOutlinerExpansionStates();
        #endif
    }

private:

#if WITH_EDITOR // defined in an auto-generated header

    struct OutlinerExpansionState
    {
        TWeakPtr<ISceneOutliner> outliner_;
        bool is_play_world_ = false; // if true, apply to the PIE counterparts of the items below
        std::vector<FName> collapsed_folder_paths_;
        std::vector<std::pair<TWeakObjectPtr<AActor>, bool>> actor_expansion_states_; // keyed by editor-world actor
    };

    //
    // Unreal's outliner doesn't preserve expansion state when a PIE session begins. It caches the expansion state of
    // each actor by object, and PIE actors are different objects than their editor-world counterparts, and it always
    // expands folders in game worlds (see FActorFolderTreeItem::FActorFolderTreeItem(...) in
    // Engine/Source/Editor/SceneOutliner/Private/ActorFolderTreeItem.cpp). So we store the expansion state of each
    // outliner before a PIE session begins, and apply it to the corresponding PIE items as they are added to the
    // outliner, which can take several frames. We only store expansion states that differ from the outliner's defaults,
    // and we only apply each expansion state once, so the user can still change the expansion state during the PIE
    // session. Only folders in the world's root (e.g., not folders inside level instances) are handled.
    //

    void preBeginPIEHandler(bool is_simulating)
    {
        SP_ASSERT(GEditor);

        outliner_expansion_states_.clear();

        UWorld* world = GEditor->GetEditorWorldContext().World();
        if (!world) {
            return;
        }

        FFolder::FRootObject world_root_object = FFolder::GetWorldRootFolder(world).GetRootObject();
        std::vector<FName> collapsed_folder_paths;
        FActorFolders::Get().ForEachFolder(*world, [world, &world_root_object, &collapsed_folder_paths](const FFolder& folder) -> bool {
            if (folder.GetRootObject() == world_root_object && !FActorFolders::Get().IsFolderExpanded(*world, folder)) {
                collapsed_folder_paths.push_back(folder.GetPath());
            }
            return true;
        });

        std::vector<AActor*> actors = UnrealUtils::findActors(world);
        for (auto& outliner : getSceneOutliners()) {
            OutlinerExpansionState outliner_expansion_state;
            outliner_expansion_state.outliner_ = outliner;
            outliner_expansion_state.is_play_world_ = true;
            outliner_expansion_state.collapsed_folder_paths_ = collapsed_folder_paths;
            for (auto actor : actors) {
                FSceneOutlinerTreeItemPtr item = outliner->GetTreeItem(FSceneOutlinerTreeItemID(actor));
                if (item && item->Flags.bIsExpanded != static_cast<bool>(actor->bDefaultOutlinerExpansionState)) {
                    outliner_expansion_state.actor_expansion_states_.push_back({actor, static_cast<bool>(item->Flags.bIsExpanded)});
                }
            }
            outliner_expansion_states_.push_back(std::move(outliner_expansion_state));
        }
    }

    void endPIEHandler(bool is_simulating)
    {
        outliner_expansion_states_.clear();
    }

    //
    // When a map is opened, Unreal's outliner expands every folder, unless the user has collapsed it in a previous
    // editor session, in which case its expansion state is loaded from a file in Saved/Config/WorldState (see
    // UWorldFolders::LoadState() in Engine/Source/Editor/UnrealEd/Private/WorldFolders.cpp). So if there is no saved
    // folder state for the map, we collapse every folder, so the outliner initially shows the world's top-level items,
    // i.e., one level more expanded than the outliner's "Collapse All" command, which also collapses the world itself.
    // We don't change the expansion state of actors, which is determined by AActor::bDefaultOutlinerExpansionState.
    // We apply these expansion states to the editor world's items as they are added to the outliner, in the same way
    // as for PIE above.
    //

    void mapOpenedHandler(const FString& filename, bool as_template)
    {
        SP_ASSERT(GEditor);

        outliner_expansion_states_.clear();

        UWorld* world = GEditor->GetEditorWorldContext().World();
        if (!world) {
            return;
        }

        if (hasWorldStateFile(world)) {
            return;
        }

        FFolder::FRootObject world_root_object = FFolder::GetWorldRootFolder(world).GetRootObject();
        std::vector<FName> collapsed_folder_paths;
        FActorFolders::Get().ForEachFolder(*world, [&world_root_object, &collapsed_folder_paths](const FFolder& folder) -> bool {
            if (folder.GetRootObject() == world_root_object) {
                collapsed_folder_paths.push_back(folder.GetPath());
            }
            return true;
        });

        for (auto& outliner : getSceneOutliners()) {
            OutlinerExpansionState outliner_expansion_state;
            outliner_expansion_state.outliner_ = outliner;
            outliner_expansion_state.is_play_world_ = false;
            outliner_expansion_state.collapsed_folder_paths_ = collapsed_folder_paths;
            outliner_expansion_states_.push_back(std::move(outliner_expansion_state));
        }
    }

    void applyOutlinerExpansionStates()
    {
        if (outliner_expansion_states_.empty() || !GEditor) {
            return;
        }

        // We apply each expansion state as soon as the corresponding item has been added to the outliner, and we keep
        // the expansion states whose items haven't been added yet, so we can try again on the next frame.
        std::vector<OutlinerExpansionState> pending_outliner_expansion_states;

        for (auto& outliner_expansion_state : outliner_expansion_states_) {
            TSharedPtr<ISceneOutliner> outliner = outliner_expansion_state.outliner_.Pin();
            if (!outliner) {
                continue;
            }

            // The PIE world doesn't exist yet when PreBeginPIE is broadcast, so we try again on the next frame.
            UWorld* world = outliner_expansion_state.is_play_world_ ? GEditor->PlayWorld.Get() : GEditor->GetEditorWorldContext().World();
            if (!world) {
                pending_outliner_expansion_states.push_back(std::move(outliner_expansion_state));
                continue;
            }
            FFolder::FRootObject world_root_object = FFolder::GetWorldRootFolder(world).GetRootObject();

            // SSceneOutliner is the only implementation of ISceneOutliner, and only SSceneOutliner exposes SetItemExpansion(...).
            SSceneOutliner* scene_outliner = static_cast<SSceneOutliner*>(outliner.Get());

            OutlinerExpansionState pending_outliner_expansion_state;
            pending_outliner_expansion_state.outliner_ = outliner_expansion_state.outliner_;
            pending_outliner_expansion_state.is_play_world_ = outliner_expansion_state.is_play_world_;

            for (auto& path : outliner_expansion_state.collapsed_folder_paths_) {
                FSceneOutlinerTreeItemPtr item = outliner->GetTreeItem(FSceneOutlinerTreeItemID(FFolder(world_root_object, path)));
                if (item) {
                    bool is_expanded = false;
                    setItemExpansion(scene_outliner, item, is_expanded);
                } else {
                    pending_outliner_expansion_state.collapsed_folder_paths_.push_back(path);
                }
            }

            for (auto& [editor_world_actor, is_expanded] : outliner_expansion_state.actor_expansion_states_) {
                if (!editor_world_actor.IsValid()) {
                    continue;
                }
                AActor* actor = outliner_expansion_state.is_play_world_ ? EditorUtilities::GetSimWorldCounterpartActor(editor_world_actor.Get()) : editor_world_actor.Get();
                FSceneOutlinerTreeItemPtr item;
                if (actor) {
                    item = outliner->GetTreeItem(FSceneOutlinerTreeItemID(actor));
                }
                if (item) {
                    setItemExpansion(scene_outliner, item, is_expanded);
                } else {
                    pending_outliner_expansion_state.actor_expansion_states_.push_back({editor_world_actor, is_expanded});
                }
            }

            if (!pending_outliner_expansion_state.collapsed_folder_paths_.empty() || !pending_outliner_expansion_state.actor_expansion_states_.empty()) {
                pending_outliner_expansion_states.push_back(std::move(pending_outliner_expansion_state));
            }
        }

        outliner_expansion_states_ = std::move(pending_outliner_expansion_states);
    }

    static std::vector<TSharedPtr<ISceneOutliner>> getSceneOutliners()
    {
        std::vector<TSharedPtr<ISceneOutliner>> outliners;
        FLevelEditorModule* level_editor_module = FModuleManager::GetModulePtr<FLevelEditorModule>("LevelEditor");
        if (!level_editor_module) {
            return outliners;
        }
        TSharedPtr<ILevelEditor> level_editor = level_editor_module->GetFirstLevelEditor();
        if (!level_editor) {
            return outliners;
        }
        for (auto& weak_outliner : level_editor->GetAllSceneOutliners()) {
            TSharedPtr<ISceneOutliner> outliner = weak_outliner.Pin();
            if (outliner) {
                outliners.push_back(outliner);
            }
        }
        return outliners;
    }

    // SSceneOutliner::SetItemExpansion(...) only notifies SSceneOutliner if the item's expansion state in the underlying
    // STreeView changes (see STreeView::Private_SetItemExpansion(...) in Engine/Source/Runtime/Slate/Public/Widgets/Views/STreeView.h).
    // But a newly added item is always collapsed in the STreeView, until SSceneOutliner sorts its items and expands each
    // item according to ISceneOutlinerTreeItem::Flags::bIsExpanded (see SSceneOutliner::Tick(...) in
    // Engine/Source/Editor/SceneOutliner/Private/SSceneOutliner.cpp). So we toggle the expansion state, which guarantees
    // that SSceneOutliner is notified, and therefore that it updates bIsExpanded and its own cached expansion state.
    static void setItemExpansion(SSceneOutliner* scene_outliner, const FSceneOutlinerTreeItemPtr& item, bool is_expanded)
    {
        SP_ASSERT(scene_outliner);
        SP_ASSERT(item);
        scene_outliner->SetItemExpansion(item, !is_expanded);
        scene_outliner->SetItemExpansion(item, is_expanded);
    }

    // Mimics UWorldFolders::GetWorldStateFilename() in Engine/Source/Editor/UnrealEd/Private/WorldFolders.cpp, which is
    // private. The engine doesn't save folder state for temporary packages, e.g., for a new map that hasn't been saved.
    static bool hasWorldStateFile(UWorld* world)
    {
        SP_ASSERT(world);
        UPackage* package = world->GetOutermost();
        SP_ASSERT(package);
        if (world->IsGameWorld() || world->IsInstanced() || FPackageName::IsTempPackage(package->GetName())) {
            return false;
        }
        FString path_name = package->GetPathName();
        uint32 path_name_crc = FCrc::MemCrc32(*path_name, sizeof(TCHAR)*path_name.Len());
        FString world_state_filename = FPaths::Combine(*FPaths::ProjectSavedDir(), TEXT("Config"), TEXT("WorldState"), *FString::Printf(TEXT("%u.json"), path_name_crc));
        return FPaths::FileExists(world_state_filename);
    }

    std::vector<OutlinerExpansionState> outliner_expansion_states_;

    FDelegateHandle pre_begin_pie_handle_;
    FDelegateHandle end_pie_handle_;
    FDelegateHandle map_opened_handle_;

#endif
};
