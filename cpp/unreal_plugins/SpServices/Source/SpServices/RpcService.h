//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <stdint.h> // uint16_t

#include <chrono> // std::chrono::duration, std::chrono::steady_clock, std::chrono::time_point
#include <limits> // std::numeric_limits
#include <memory> // std::unique_ptr
#include <thread> // std::this_thread::sleep_for

#include "SpCore/Config.h"

#include "SpServices/RpcServer.h"
#include "SpServices/Service.h"

class RpcService : public Service
{
public:
    RpcService()
    {
        SP_LOG_CURRENT_FUNCTION();
        SP_LOG("Creating RPC server...");

        // Create RPC server, allocate port, but don't launch yet. We defer launching the server until the
        // first beginFrame() to give all other services a chance to bind their entry points. As long as all
        // services bind their entry points before the first beginFrame(), then all entry points on all
        // services will be available as soon as an RPC client connects.

        int rpc_server_port = 30000;
        double create_rpc_server_max_time_seconds   = 30.0;
        double create_rpc_server_sleep_time_seconds = 1.0;
        if (Config::isInitialized()) {
            rpc_server_port = Config::get<int>("SP_SERVICES.RPC_SERVICE.RPC_SERVER_PORT");
            create_rpc_server_max_time_seconds = Config::get<double>("SP_SERVICES.RPC_SERVICE.CREATE_RPC_SERVER_MAX_TIME_SECONDS");
            create_rpc_server_sleep_time_seconds = Config::get<double>("SP_SERVICES.RPC_SERVICE.CREATE_RPC_SERVER_SLEEP_TIME_SECONDS");
        }

        SP_ASSERT(rpc_server_port >= 0 && rpc_server_port <= std::numeric_limits<uint16_t>::max());
        SP_ASSERT(create_rpc_server_max_time_seconds >= 0.0);
        SP_ASSERT(create_rpc_server_sleep_time_seconds > 0.0);

        // If the port is already in use, we retry until it becomes available. This is useful when switching projects
        // in the Unreal Editor, because the editor launches the new project in FUnrealEdMisc::OnExit(), which is called
        // before the old project releases the port in SpServices::enginePreExitHandler().

        std::chrono::time_point<std::chrono::steady_clock> start_time = std::chrono::steady_clock::now();
        std::chrono::duration<double> sleep_time(create_rpc_server_sleep_time_seconds);

        SP_LOG("Attempting to create an RPC server on port ", rpc_server_port, " for up to ", create_rpc_server_max_time_seconds, " seconds, retrying every ", create_rpc_server_sleep_time_seconds, " seconds...");

        bool success = tryCreateRpcServer(rpc_server_port);
        double elapsed_time_seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time).count();
        while (!success && elapsed_time_seconds < create_rpc_server_max_time_seconds) {
            std::this_thread::sleep_for(sleep_time);
            success = tryCreateRpcServer(rpc_server_port);
            elapsed_time_seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time).count();
        }

        if (!success) {
            SP_LOG("    ERROR: Couldn't create an RPC server. The Unreal Editor might be open already, or there might be another SPEAR executable running in the background. Close the Unreal Editor and other SPEAR executables, or change SP_SERVICES.RPC_SERVICE.RPC_SERVER_PORT to a different unused port, and try launching again.");
            SP_ASSERT(false);
        }

        SP_LOG("Finished waiting to create an RPC server, which succeeded after ", elapsed_time_seconds, " seconds.");
    }

    ~RpcService() override
    {
        SP_LOG_CURRENT_FUNCTION();
        SP_LOG("Destroying RPC server...");

        SP_ASSERT(rpc_server_);
        rpc_server_->closeSessions();
        rpc_server_->stop();
        rpc_server_ = nullptr;
    }

    static std::unique_ptr<RpcService> create();

    std::unique_ptr<RpcServer> rpc_server_;

protected:
    void beginFrame() override
    {
        Service::beginFrame();

        // Launch RPC server.
        if (!initialized_) {
            SP_LOG_CURRENT_FUNCTION();
            SP_LOG("Launching RPC server...");
            rpc_server_->asyncRun();
            initialized_ = true;
        }
    }

private:
    bool tryCreateRpcServer(int rpc_server_port)
    {
        try {
            rpc_server_ = std::make_unique<RpcServer>(static_cast<uint16_t>(rpc_server_port));
            SP_ASSERT(rpc_server_);
            return true;
        } catch (...) {
            return false;
        }
    }

    bool initialized_ = false;
};
