#pragma once

namespace lili {

class ECSWorld;
class ThreadPool;

class MovementSystem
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
