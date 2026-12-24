#pragma once
#include <nuclear>

namespace module::platform {
    class RCSSServerMJ : public NUClear::Reactor {
    public:
        explicit RCSSServerMJ(std::unique_ptr<NUClear::Environment> environment);
    };
}  // namespace module::platform
