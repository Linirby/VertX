#pragma once

namespace lili {

class ECSWorld;
class ThreadPool;

class DynamicBodySystem
{
public:
    static void
    fixedUpdate(
        ECSWorld& registry,
        float dt,
        ThreadPool* thread_pool = nullptr
    );
};

} // namespace lili
