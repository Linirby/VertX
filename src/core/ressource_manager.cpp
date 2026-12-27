#include "lili2d/core/resource_manager.hpp"
#include <cstdint>
#include <filesystem>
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

ResourceManagerBase::ResourceManagerBase() = default;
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
    auto it = resources.find(key);
    if (it != resources.end())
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
        if (readWriteTime(filepath, write_time) && write_time != -1) {
            record.watched_files.push_back({ filepath, write_time });
            record.last_write_time = write_time;
        }
    }

    void* ptr = record.resource.get();
    resources[key] = std::move(record);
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
    auto it = resources.find(key);
    if (it != resources.end())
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
        if (readWriteTime(fp, write_time) && write_time != -1) {
            record.last_write_time = write_time;
            record.watched_files.push_back({ fp, write_time });
        }
    }

    void* ptr = record.resource.get();
    resources[key] = std::move(record);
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
    resources[key] = std::move(record);
    return ptr;
}

void*
ResourceManagerBase::getRaw(std::string_view key) const noexcept
{
    auto it = resources.find(key);
    if (it == resources.end())
        return nullptr;
    return it->second.resource.get();
}

void*
ResourceManagerBase::getRawRef(std::string_view key) const
{
    if (void* ptr = getRaw(key))
        return ptr;
    throw std::runtime_error(
        std::string("ResourceManager::getRef asset not found: {}").append(key)
    );
}

} // namespace lili
