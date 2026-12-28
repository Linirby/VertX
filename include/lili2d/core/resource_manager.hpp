#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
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

    explicit ResourceManagerBase(MoveAssignFn moveAssign = nullptr);
    virtual ~ResourceManagerBase();

    ResourceManagerBase(const ResourceManagerBase&) = delete;
    ResourceManagerBase&
    operator=(const ResourceManagerBase&) = delete;
    ResourceManagerBase(ResourceManagerBase&&) noexcept;
    ResourceManagerBase&
    operator=(ResourceManagerBase&&) noexcept;

    /// @brief Checks if a resource with the key exists.
    /// @param key Resource identifier.
    /// @return True if resource exists in cache.
    [[nodiscard]] bool
    has(std::string_view key) const noexcept;

    /// @brief Unloads a single resource by key.
    /// @param key Resource identifier.
    /// @return True if resource was found and unloaded.
    [[nodiscard]] bool
    unload(std::string_view key);

    /// @brief Unloads all resources matching a specific scope.
    /// @param scope Scope tag to clear.
    /// @return Number of resources unloaded.
    [[nodiscard]] size_t
    unloadScope(std::string_view scope);

    /// @brief Clears all cached resources.
    void
    clear() noexcept;

    /// @brief Gets total number of managed resources.
    /// @return Resource count.
    [[nodiscard]] size_t
    count() const noexcept;

    /// @brief Polls file modification times for watched assets and reloads
    /// modified files.
    void
    checkHotReload();

    /// @brief Enables or disables hot reloading file polling.
    /// @param enabled True to enable file watcher checks.
    void
    setHotReload(bool enabled) noexcept;

    /// @brief Checks if hot reloading is enabled.
    /// @return True if enabled.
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
        ErasedPtr resource = { nullptr, nullptr };
        int64_t last_write_time = 0;
    };

    StringMap<ResourceRecord> m_resources;
    MoveAssignFn m_moveAssign = nullptr;
    bool m_hot_reload = false;
};

/// @brief Generic scoped resource manager with hot-reloading support.
/// @tparam T Type of resource managed.
template<typename T>
class ResourceManager : public ResourceManagerBase
{
public:
    using LoaderFunc = std::function<std::unique_ptr<T>(const std::string&)>;
    using ReloaderFunc = std::function<bool(T&, const std::string&)>;

    ResourceManager()
      : ResourceManagerBase(getMoveAssign())
    {
    }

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
            wrapReloader(std::move(reloader))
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
        return static_cast<T*>(loadRaw(
            key,
            filepaths,
            wrapLoader(std::move(loader)),
            scope,
            wrapReloader(std::move(reloader))
        ));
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
        return static_cast<T*>(
            emplaceRaw(key, erasePtr(std::move(resource)), scope)
        );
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
        return *static_cast<T*>(getRawRef(key));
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
        return [fn = std::move(loader)](const std::string& path) -> ErasedPtr {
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
                *static_cast<T*>(dst) = std::move(*static_cast<T*>(src));
            };
        else
            return nullptr;
    }
};

} // namespace lili
