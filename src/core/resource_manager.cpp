#include "lili2d/core/resource_manager.hpp"
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <system_error>

namespace lili {

namespace {

[[nodiscard]] bool
readWriteTime(const std::string& path, int64_t& out) noexcept
{
    std::error_code ec;
    auto ft = std::filesystem::last_write_time(path, ec);
    if (ec)
        return false;
    out = ft.time_since_epoch().count();
    return true;
}

} // namespace

ResourceManagerBase::ResourceManagerBase(MoveAssignFn moveAssign)
  : m_moveAssign(moveAssign)
{
}
ResourceManagerBase::~ResourceManagerBase() = default;
ResourceManagerBase::ResourceManagerBase(ResourceManagerBase&&) noexcept =
    default;
ResourceManagerBase&
ResourceManagerBase::operator=(ResourceManagerBase&&) noexcept = default;

void*
ResourceManagerBase::loadRaw(
    const std::string& key,
    const std::string& filepath,
    ErasedLoader loader,
    const std::string& scope,
    ErasedReloader reloader
)
{
    auto it = m_resources.find(key);
    if (it != m_resources.end())
        return it->second.resource.get();

    if (!loader)
        throw std::runtime_error(
            "ResourceManager::load failed: loader function is null for "
            "key: " +
            key
        );

    ErasedPtr res = loader(filepath);
    if (!res)
        throw std::runtime_error(
            "ResourceManager::load failed to load asset at path: " + filepath
        );

    ResourceRecord record = {
        .filepath = filepath,
        .scope = scope,
        .loader = std::move(loader),
        .reloader = std::move(reloader),
        .resource = std::move(res),
    };

    if (!filepath.empty()) {
        int64_t write_time = -1;
        if (readWriteTime(filepath, write_time)) {
            record.watched_files.push_back({ filepath, write_time });
            record.last_write_time = write_time;
        }
    }

    void* ptr = record.resource.get();
    m_resources[key] = std::move(record);
    return ptr;
}

void*
ResourceManagerBase::loadRaw(
    const std::string& key,
    const std::vector<std::string>& filepaths,
    ErasedLoader loader,
    const std::string& scope,
    ErasedReloader reloader
)
{
    auto it = m_resources.find(key);
    if (it != m_resources.end())
        return it->second.resource.get();

    if (!loader)
        throw std::runtime_error(
            "ResourceManager::load failed: loader function is null for "
            "key: " +
            key
        );

    std::string primary_path = filepaths.empty() ? "" : filepaths[0];
    ErasedPtr res = loader(primary_path);
    if (!res)
        throw std::runtime_error(
            "ResourceManager::load failed to load asset at path: " +
            primary_path
        );

    ResourceRecord record = {
        .filepath = primary_path,
        .scope = scope,
        .loader = std::move(loader),
        .reloader = std::move(reloader),
        .resource = std::move(res),
    };

    for (const auto& fp : filepaths) {
        if (fp.empty())
            continue;
        int64_t write_time = -1;
        if (readWriteTime(fp, write_time)) {
            record.last_write_time = write_time;
            record.watched_files.push_back({ fp, write_time });
        }
    }

    void* ptr = record.resource.get();
    m_resources[key] = std::move(record);
    return ptr;
}

void*
ResourceManagerBase::emplaceRaw(
    const std::string& key,
    ErasedPtr resource,
    const std::string& scope
)
{
    if (!resource)
        throw std::runtime_error(
            "ResourceManager::emplace failed: resource is null for key: " + key
        );

    ResourceRecord record{
        .scope = scope,
        .resource = std::move(resource),
    };

    void* ptr = record.resource.get();
    m_resources[key] = std::move(record);
    return ptr;
}

void*
ResourceManagerBase::getRaw(std::string_view key) const noexcept
{
    auto it = m_resources.find(key);
    if (it == m_resources.end())
        return nullptr;
    return it->second.resource.get();
}

void*
ResourceManagerBase::getRawRef(std::string_view key) const
{
    if (void* ptr = getRaw(key))
        return ptr;
    throw std::runtime_error(
        std::string("ResourceManager::getRef asset not found: ").append(key)
    );
}

bool
ResourceManagerBase::has(std::string_view key) const noexcept
{
    return m_resources.find(key) != m_resources.end();
}

bool
ResourceManagerBase::unload(std::string_view key)
{
    auto it = m_resources.find(key);
    if (it == m_resources.end())
        return false;
    m_resources.erase(it);
    return true;
}

size_t
ResourceManagerBase::unloadScope(std::string_view scope)
{
    size_t unloaded = 0;
    for (auto it = m_resources.begin(); it != m_resources.end();) {
        if (it->second.scope != scope)
            ++it;
        else {
            it = m_resources.erase(it);
            ++unloaded;
        }
    }
    return unloaded;
}

void
ResourceManagerBase::clear() noexcept
{
    m_resources.clear();
}

size_t
ResourceManagerBase::count() const noexcept
{
    return m_resources.size();
}

void
ResourceManagerBase::checkHotReload()
{
    if (!m_hot_reload)
        return;

    for (auto& [key, record] : m_resources) {
        if (record.watched_files.empty() && record.filepath.empty())
            continue;

        bool needs_reload = false;
        std::vector<int64_t> current_times;

        if (!record.watched_files.empty()) {
            current_times.reserve(record.watched_files.size());
            for (const auto& watched : record.watched_files) {
                if (watched.path.empty()) {
                    current_times.push_back({});
                    continue;
                }
                int64_t current_write_time = -1;
                if (!readWriteTime(watched.path, current_write_time)) {
                    current_times.push_back(watched.last_write_time);
                    continue;
                }
                current_times.push_back(current_write_time);
                if (current_write_time > watched.last_write_time)
                    needs_reload = true;
            }
        } else if (!record.filepath.empty()) {
            int64_t current_write_time = -1;
            if (readWriteTime(record.filepath, current_write_time)) {
                current_times.push_back(current_write_time);
                if (current_write_time > record.last_write_time)
                    needs_reload = true;
            }
        }

        if (!needs_reload)
            continue;

        auto update_timestamps = [&]() {
            if (!record.watched_files.empty()) {
                for (size_t i = 0; i < record.watched_files.size(); ++i)
                    record.watched_files[i].last_write_time = current_times[i];
                record.last_write_time =
                    record.watched_files[0].last_write_time;
            } else if (!current_times.empty())
                record.last_write_time = current_times[0];
        };

        try {
            std::string primary_path =
                (!record.watched_files.empty() ? record.watched_files[0].path
                                               : record.filepath);
            if (record.reloader && record.resource)
                record.reloader(record.resource.get(), primary_path);
            else if (record.loader && record.resource) {
                ErasedPtr fresh = record.loader(primary_path);
                if (fresh) {
                    if (m_moveAssign)
                        m_moveAssign(record.resource.get(), fresh.get());
                    else
                        record.resource = std::move(fresh);
                }
            }
            update_timestamps();
        } catch (const std::exception& e) {
            update_timestamps();
            std::fprintf(
                stderr,
                "Hot reload failed for key \'%s\': %s\n",
                key.c_str(),
                e.what()
            );
        }
    }
}

void
ResourceManagerBase::setHotReload(bool enabled) noexcept
{
    m_hot_reload = enabled;
}

bool
ResourceManagerBase::isHotReloadEnabled() const noexcept
{
    return m_hot_reload;
}

} // namespace lili
