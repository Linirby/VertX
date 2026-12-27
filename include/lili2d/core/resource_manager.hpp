#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

#include "lili2d/core/string_hash.hpp"

namespace lili {

class ResourceManagerBase
{
public:
    using ErasedPtr = std::unique_ptr<void, void (*)(void*)>;
    using ErasedLoader = std::function<ErasedPtr(const std::string&)>;
    using ErasedReloader = std::function<bool(void*, const std::string&)>;
    using MoveAssignFn = void (*)(void* dst, void* src);

    ResourceManagerBase();
    virtual ~ResourceManagerBase();

    ResourceManagerBase(const ResourceManagerBase&) = delete;
    ResourceManagerBase&
    operator=(const ResourceManagerBase&) = delete;
    ResourceManagerBase(ResourceManagerBase&&) noexcept;
    ResourceManagerBase&
    operator=(ResourceManagerBase&&) noexcept;

    [[nodiscard]] bool
    has(std::string_view key) const noexcept;
    [[nodiscard]] bool
    unload(std::string_view key);
    [[nodiscard]] size_t
    unloadScope(std::string_view scope);
    void
    clear() noexcept;
    [[nodiscard]] size_t
    count() const noexcept;

    void
    checkHotReload();
    void
    setHotReloadEnabled(bool enabled) noexcept;
    [[nodiscard]] bool
    isHotReloadEnabled() const noexcept;

protected:
    void*
    loadRaw(
        const std::string& key,
        const std::string& filepath,
        ErasedLoader loader,
        const std::string& scope,
        ErasedReloader reloader
    );
    void*
    loadRaw(
        const std::string& key,
        const std::vector<std::string>& filepaths,
        ErasedLoader loader,
        const std::string& scope,
        ErasedReloader reloader
    );
    void*
    emplaceRaw(
        const std::string& key,
        ErasedPtr resource,
        const std::string& scope
    );

    [[nodiscard]] void*
    getRaw(std::string_view key) const noexcept;
    [[nodiscard]] void*
    getRawRef(std::string_view key) const;

private:
    struct WatchedFile
    {
        std::string path;
        int64_t last_write_time = 0;
    };

    struct ResourceRecord
    {
        std::string filepath = "";
        std::string scope = "";
        ErasedLoader loader = nullptr;
        ErasedReloader reloader = nullptr;
        std::vector<WatchedFile> watched_files{};
        ErasedPtr resource;
        int64_t last_write_time = 0;
    };

    StringMap<ResourceRecord> resources;
    bool hot_reload_enabled = false;
};

/// @brief Generic scoped resource manager with hot-reloading support.
/// @tparam T Type of resource managed.
template<typename T>
class ResourceManager : public ResourceManagerBase
{
public:
    /// @brief Function type for loading a resource from a file path.
    using LoaderFunc = std::function<std::unique_ptr<T>(const std::string&)>;
    /// @brief Function type for reloading a resource in-place from a file path.
    using ReloaderFunc = std::function<bool(T&, const std::string&)>;

    /// @brief Loads or retrieves a cached resource by key.
    /// @param key Unique string identifier.
    /// @param filepath Path to the resource file.
    /// @param loader Function that constructs a unique_ptr<T> from a filepath.
    /// @param scope Resource scope tag (default: "global").
    /// @param reloader Optional custom in-place reloader for hot reloading.
    /// @return Raw pointer to the loaded resource.
    T*
    load(
        const std::string& key,
        const std::string& filepath,
        LoaderFunc loader,
        const std::string& scope = "global",
        ReloaderFunc reloader = nullptr
    )
    {
        return static_cast<T*>(loadRaw(
            key,
            filepath,
            wrapLoader(std::move(loader)),
            scope,
            wrapReloader(std::move(reloader)),
            getMoveAssign()
        ));
    }

    /// @brief Loads or retrieves a cached resource watching multiple filepaths.
    /// @param key Unique string identifier.
    /// @param filepaths Vector of filepaths to watch for hot reloading.
    /// @param loader Function that constructs a unique_ptr<T> from the primary
    /// filepath.
    /// @param scope Resource scope tag (default: "global").
    /// @param reloader Optional custom in-place reloader for hot reloading.
    /// @return Raw pointer to the loaded resource.
    T*
    load(
        const std::string& key,
        const std::vector<std::string>& filepaths,
        LoaderFunc loader,
        const std::string& scope = "global",
        ReloaderFunc reloader = nullptr
    )
    {
        return static_cast<T*>(
            loadRaw(key, filepaths, loader, scope, reloader)
        );
    }

    /// @brief Loads or retrieves a cached resource using filepath as key.
    /// @param filepath Path to the resource file.
    /// @param loader Function that constructs a unique_ptr<T> from a filepath.
    /// @param scope Resource scope tag (default: "global").
    /// @param reloader Optional custom in-place reloader for hot reloading.
    /// @return Raw pointer to the loaded resource.
    T*
    load(
        const std::string& filepath,
        LoaderFunc loader,
        const std::string& scope = "global",
        ReloaderFunc reloader = nullptr
    )
    {
        return load(
            filepath, filepath, std::move(loader), scope, std::move(reloader)
        );
    }

    /// @brief Emplaces a pre-constructed resource into the cache.
    /// @param key Unique string identifier.
    /// @param resource Ownership of pre-constructed unique_ptr<T>.
    /// @param scope Resource scope tag (default: "global").
    /// @return Raw pointer to the emplaced resource.
    T*
    emplace(
        const std::string& key,
        std::unique_ptr<T> resource,
        const std::string& scope = "global"
    )
    {
        return static_cast<T*>(emplaceRaw(key, resource, scope));
    }

    /// @brief Retrieves a cached resource by key.
    /// @param key Resource identifier.
    /// @return Raw pointer to resource, or nullptr if not found.
    [[nodiscard]] T*
    get(std::string_view key) const noexcept
    {
        return static_cast<T*>(getRaw(key));
    }

    /// @brief Retrieves a reference to a cached resource by key.
    /// @param key Resource identifier.
    /// @return Reference to the resource. Throws std::runtime_error if not
    /// found.
    [[nodiscard]] T&
    getRef(std::string_view key) const
    {
        return getRawRef(key);
    }

    /// @brief Checks if a resource with the key exists.
    /// @param key Resource identifier.
    /// @return True if resource exists in cache.
    [[nodiscard]] bool
    has(std::string_view key) const noexcept
    {
        return resources.find(key) != resources.end();
    }

    /// @brief Unloads a single resource by key.
    /// @param key Resource identifier.
    /// @return True if resource was found and unloaded.
    bool
    unload(std::string_view key)
    {
        auto it = resources.find(key);
        if (it == resources.end())
            return false;
        resources.erase(it);
        return true;
    }

    /// @brief Unloads all resources matching a specific scope.
    /// @param scope Scope tag to clear.
    /// @return Number of resources unloaded.
    size_t
    unloadScope(std::string_view scope) override
    {
        size_t unloaded = 0;
        for (auto it = resources.begin(); it != resources.end();) {
            if (it->second.scope != scope)
                ++it;
            else {
                it = resources.erase(it);
                ++unloaded;
            }
        }
        return unloaded;
    }

    /// @brief Clears all cached resources.
    void
    clear() noexcept override
    {
        resources.clear();
    }

    /// @brief Gets total number of managed resources.
    /// @return Resource count.
    [[nodiscard]] size_t
    count() const noexcept override
    {
        return resources.size();
    }

    /// @brief Polls file modification times for watched assets and reloads
    /// modified files.
    void
    checkHotReload() override
    {
        if (!hot_reload_enabled)
            return;

        for (auto& [key, record] : resources) {
            if (record.watched_files.empty() && record.filepath.empty())
                continue;

            bool needs_reload = false;
            std::vector<std::filesystem::file_time_type> current_times;

            if (!record.watched_files.empty()) {
                current_times.reserve(record.watched_files.size());
                for (const auto& watched : record.watched_files) {
                    if (watched.path.empty()) {
                        current_times.push_back({});
                        continue;
                    }
                    std::error_code ec;
                    auto current_write_time =
                        std::filesystem::last_write_time(watched.path, ec);
                    if (ec) {
                        current_times.push_back(watched.last_write_time);
                        continue;
                    }
                    current_times.push_back(current_write_time);
                    if (current_write_time > watched.last_write_time)
                        needs_reload = true;
                }
            } else if (!record.filepath.empty()) {
                std::error_code ec;
                auto current_write_time =
                    std::filesystem::last_write_time(record.filepath, ec);
                if (!ec) {
                    current_times.push_back(current_write_time);
                    if (current_write_time > record.last_write_time)
                        needs_reload = true;
                }
            }

            if (!needs_reload)
                continue;

            auto update_timestamps = [&]() {
                if (!record.watched_files.empty()) {
                    for (size_t i = 0; i < record.watched_files.size(); ++i) {
                        record.watched_files[i].last_write_time =
                            current_times[i];
                    }
                    record.last_write_time =
                        record.watched_files[0].last_write_time;
                } else if (!current_times.empty()) {
                    record.last_write_time = current_times[0];
                }
            };

            try {
                std::string primary_path = !record.watched_files.empty()
                                               ? record.watched_files[0].path
                                               : record.filepath;
                if (record.reloader && record.resource)
                    record.reloader(*record.resource, primary_path);
                else if (record.loader && record.resource) {
                    std::unique_ptr<T> fresh = record.loader(primary_path);
                    if (fresh) {
                        if constexpr (std::is_move_assignable_v<T>)
                            *record.resource = std::move(*fresh);
                        else
                            record.resource = std::move(fresh);
                    }
                }
                update_timestamps();
            } catch (const std::exception& e) {
                update_timestamps();
                std::fprintf(
                    stderr,
                    "Hot reload failed for key \'%s\': %s",
                    key,
                    e.what()
                );
            }
        }
    }

    /// @brief Enables or disables hot reloading file polling.
    /// @param enabled True to enable file watcher checks.
    void
    setHotReloadEnabled(bool enabled) noexcept override
    {
        hot_reload_enabled = enabled;
    }

    /// @brief Checks if hot reloading is enabled.
    /// @return True if enabled.
    [[nodiscard]] bool
    isHotReloadEnabled() const noexcept override
    {
        return hot_reload_enabled;
    }

private:
    static ErasedPtr
    erasePtr(std::unique_ptr<T> ptr) noexcept
    {
        return ErasedPtr(ptr.release(), [](void* raw) {
            delete static_cast<T*>(raw);
        });
    }

    static ErasedLoader
    wrapLoader(LoaderFunc loader)
    {
        if (!loader)
            return nullptr;
        return [fn = std::move(loader)](const std::string* path) -> ErasedPtr {
            return erasePtr(fn(path));
        };
    }

    static ErasedReloader
    wrapReloader(ReloaderFunc reloader)
    {
        if (!reloader)
            return nullptr;
        return [fn = std::move(reloader)](
                   void* raw, const std::string& path
               ) -> bool { return fn(*static_cast<T*>(raw), path); };
    }

    static constexpr MoveAssignFn
    getMoveAssign() noexcept
    {
        if constexpr (std::is_move_assignable_v<T>)
            return [](void* dst, void* src) {
                *static_cast<T*>(dst) = std::move(*static_cast<T*>(src))
            };
        else
            return nullptr;
    }
};

} // namespace lili
