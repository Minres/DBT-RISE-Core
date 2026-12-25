#include <iss/arch_if.h>
#include <iss/vm_plugin.h>

#include <cstdio>
#include <cstdlib>

namespace {

class probe_plugin final : public iss::vm_plugin {
    bool registration(const char*, iss::vm_if& vm) override {
        auto* arch = vm.get_arch();
        if(!arch)
            std::abort();
        instrumentation = arch->get_instrumentation_if();
        if(!instrumentation || instrumentation->core_type_name().empty())
            std::abort();
        vm.reset(0x100);
        if(instrumentation->get_next_pc() != 0x100)
            std::abort();
        vm.reset();
        if(instrumentation->get_next_pc() != 0)
            std::abort();
        std::fputs("plugin registered and reset\n", stderr);
        return true;
    }

    iss::sync_type get_sync() override { return iss::ALL_SYNC; }

    void callback(iss::instr_info_t info) override {
        if(info.phase_id == iss::PRE_SYNC) {
            ++pre;
            instrumentation->get_pc();
        } else if(info.phase_id == iss::POST_SYNC) {
            ++post;
            instrumentation->get_instr_count();
        } else {
            std::abort();
        }
    }

    iss::instrumentation_if* instrumentation{nullptr};
    unsigned pre{0};
    unsigned post{0};

public:
    ~probe_plugin() override {
        if(!pre || !post)
            std::abort();
        std::fprintf(stderr, "plugin teardown (pre=%u post=%u)\n", pre, post);
    }
};

} // namespace

extern "C" iss::vm_plugin* initPlugin(std::size_t, const char*[]) { return new probe_plugin; }
