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

The following applies to Commit 8699156 (end of 2026).
The current implementation of the the plugin interface in the [MINRES RISC-V VP](https://github.com/Minres/RISCV-VP) has some expectations towards plugins.  
Plugins are expected to be shared objects (.so) and provide the free `initPlugin` function with C-linkage and implement the abstract base class `vm_plugin`.

The smallest viable plugin looks like the following:

```C++
#include "iss/vm_plugin.h"
#include "iss/vm_types.h"
#include <print>
using namespace iss;
class my_plugin : public vm_plugin {
  bool registration(const char *const, vm_if &) override { return true; }
  sync_type get_sync() override {
    // The enum decides when this plugins callback gets exercised
    return ALL_SYNC;
  } 
  void callback(instr_info_t iit) override {
    if (iit.phase_id == PRE_SYNC)
      std::println("Hello from callback from the start of an instruction");
    else if (iit.phase_id == POST_SYNC)
      std::println("Hello from callback from the end of an instruction");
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
iss::vm_plugin *initPlugin(int argc, char ** argv) { return new my_plugin(); }
}
```