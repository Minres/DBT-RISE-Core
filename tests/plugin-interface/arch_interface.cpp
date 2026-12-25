#include <iss/arch_if.h>
#include <iss/vm_plugin.h>

#include <cstdio>
#include <cstdlib>
#include <memory>

namespace {

void require(bool condition, const char* message) {
    if(!condition) {
        std::fprintf(stderr, "%s\n", message);
        std::abort();
    }
}

class test_arch : public iss::arch_if {
public:
    explicit test_arch(bool& destroyed)
    : destroyed(destroyed) {}
    ~test_arch() override { destroyed = true; }

    void reset(uint64_t address) override { pc = address; }
    std::pair<uint64_t, bool> load_file(const std::string&, int type) override { return {pc, type == -1}; }
    uint8_t* get_regs_base_ptr() override { return &value; }

    iss::status read(const iss::addr_t& addr, unsigned length, uint8_t* data) override {
        if(length != 1)
            return iss::Err;
        require(addr.type == iss::address_type::VIRTUAL && addr.access == iss::access_type::DEBUG_READ && addr.space == 3 &&
                    addr.val == 0x1234,
                "Read address was altered");
        *data = value;
        return iss::Ok;
    }

    iss::status read(iss::address_type type, iss::access_type access, uint32_t space, uint64_t addr, unsigned length,
                     uint8_t* data) override {
        ++expanded_reads;
        return arch_if::read(type, access, space, addr, length, data);
    }

    iss::status write(const iss::addr_t& addr, unsigned length, const uint8_t* data) override {
        if(length != 1)
            return iss::NotSupported;
        require(addr.type == iss::address_type::PHYSICAL && addr.access == iss::access_type::DEBUG_WRITE && addr.space == 3 &&
                    addr.val == 0x1234,
                "Write address was altered");
        value = *data;
        return iss::Ok;
    }

    unsigned expanded_reads{0};

private:
    bool& destroyed;
    uint64_t pc{0};
    uint8_t value{0};
};

} // namespace

int main() {
    using namespace iss;
    bool destroyed = false;
    auto impl = std::make_unique<test_arch>(destroyed);
    auto& test = *impl;
    std::unique_ptr<arch_if> arch(std::move(impl));
    addr_t read_addr{address_type::VIRTUAL, access_type::DEBUG_READ, 3, 0x1234};
    auto previous = read_addr++;
    require(previous.val == 0x1234 && previous.space == 3 && read_addr.val == 0x1235, "Address copy lost state");
    const addr_t write_addr{address_type::PHYSICAL, access_type::DEBUG_WRITE, 3, 0x1234};
    uint8_t value = 0xa5;
    require(arch->write(write_addr, 1, &value) == Ok, "Address-object write failed");
    value = 0;
    require(arch->read(previous, 1, &value) == Ok && value == 0xa5, "Address-object read failed");
    require(arch->read(previous, 0, &value) == Err, "Read did not propagate failure");
    require(arch->write(write_addr.type, write_addr.access, write_addr.space, write_addr.val, 0, &value) == NotSupported,
            "Expanded write did not propagate failure");
    value = 0x5a;
    require(arch->write(write_addr.type, write_addr.access, write_addr.space, write_addr.val, 1, &value) == Ok,
            "Expanded write failed");
    value = 0;
    require(arch->read(previous.type, previous.access, previous.space, previous.val, 1, &value) == Ok && value == 0x5a &&
                test.expanded_reads == 1,
            "Expanded read did not forward through the override");

    arch->disass_output(0x1234, "instruction");
    arch->disass_output("instruction");
    require(!arch->can_handle_unknown_instruction() && !std::get<0>(arch->handle_unknown_instruction(0x1234, 1, &value)),
            "Default unknown-instruction hook handled an instruction");
    arch->reset(0x1234);
    require(arch->load_file("unused") == std::make_pair(uint64_t{0x1234}, true), "Reset or default file type changed");
    require(*arch->get_regs_base_ptr() == value, "Register pointer did not address the register storage");
    require(!arch->get_instrumentation_if() && !arch->get_checkpoint_if(), "Default optional interfaces should be absent");
    arch.reset();
    require(destroyed, "Virtual destruction did not reach the architecture");

    static_assert(sizeof(instr_info_t) == sizeof(uint64_t));
    const instr_info_t info{0x12, 0x3456, 0x789a, 0xbc};
    require(info() == UINT64_C(0x123456789abc0000), "Plugin instruction metadata packing changed");
}
