# DBT-RISE
A versatile Dynamic Binary Translation (DBT) based environment to implement instruction set simulators (ISS)

This library contains the core elements of DBT-RISE and as such is intended to be part of a target project like [DBT-RISE-RISCV](https://github.com/Minres/DBT-RISE-RISCV) or [HIFIFE1-VP](https://github.com/Minres/HIFIVE1-VP).

It implements the basic structure to quickly develop ISS using dynamic binary translation using different options for a backend.

The different backends are:
- interp: An interpreter based backend without any dbt
- tcc: c compiler without any optimizations
- llvm: llvm IR with optimizations from llvm
- asmjit: direct host assembly generation

## Writing plugins

DBT-RISE loads plugins from shared objects. Each plugin implements `iss::vm_plugin` and exports `initPlugin` with C linkage.

A plugin can consume the canonical C++17 headers from a Core checkout without building Core or SCC.

```cmake
add_subdirectory("${DBT_RISE_CORE_SOURCE_DIR}/plugin-interface" dbt-rise-plugin-interface)
add_library(myplugin MODULE myplugin.cpp)
target_link_libraries(myplugin PRIVATE dbt-rise-plugin-interface)
```

Set `DBT_RISE_CORE_SOURCE_DIR` to the same Core revision used by the host. The virtual memory and callback operations change the `iss::arch_if` C++ ABI. Rebuild Core, the ISS, the VP, and every loaded plugin together before running them with this interface.

The smallest viable plugin looks like the following:

```C++
#include "iss/vm_plugin.h"
#include "iss/vm_types.h"
#include <cstddef>
#include <cstdio>
using namespace iss;
class my_plugin : public vm_plugin {
  bool registration(const char *const, vm_if &) override { return true; }
  sync_type get_sync() override {
    // The enum decides when this plugins callback gets exercised
    return ALL_SYNC;
  } 
  void callback(instr_info_t iit) override {
    if (iit.phase_id == PRE_SYNC)
      std::puts("Start of instruction");
    else if (iit.phase_id == POST_SYNC)
      std::puts("End of instruction");
    return;
  }
};
// Required for the plugin loader to find the plugin
extern "C" {
// Assume the plugin is called like so:
// riscv-vp <...> --plugin myplugin.so="arg0;arg1"
// in the current implementation of the VP sets argc to 1 and argv to a ptr pointing to the char* "arg0;arg1"
// 
// If no further arguments need to be supplied to the plugin it can also be called using CCI parameters:
// riscv-vp <...> -p "tb.top.core_complex.plugins=myplugin.so" 
iss::vm_plugin *initPlugin(std::size_t, const char*[]) { return new my_plugin(); }
}
```
