/*******************************************************************************
 * Copyright (C) 2017 - 2023, MINRES Technologies GmbH
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice,
 *    this list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its contributors
 *    may be used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 * Contributors:
 *       eyck@minres.com - initial API and implementation
 ******************************************************************************/

#ifndef _ISS_VM_PLUGIN_H_
#define _ISS_VM_PLUGIN_H_

#include "iss/vm_types.h"
#include "plugin_util.h"
#include "vm_if.h"

#include <cstdint>
#include <limits>

namespace iss {

union instr_info_t {
    using StorageType = uint64_t;
    struct {
        StorageType val;
    } backing;
    detail::BitFieldMember<StorageType, 56, 8> cluster_id;
    detail::BitFieldMember<StorageType, 40, 16> core_id;
    detail::BitFieldMember<StorageType, 24, 16> instr_id;
    detail::BitFieldMember<StorageType, 16, 8> phase_id;

    instr_info_t(StorageType value = 0)
    : backing{value} {}

    instr_info_t(unsigned _cluster_id, unsigned _core_id, unsigned _instr_id, unsigned _phase_id)
    : instr_info_t() {
        cluster_id = _cluster_id & std::numeric_limits<uint8_t>::max();
        core_id = _core_id & std::numeric_limits<uint16_t>::max();
        instr_id = _instr_id & std::numeric_limits<uint16_t>::max();
        phase_id = _phase_id & std::numeric_limits<uint8_t>::max();
    }

    instr_info_t& operator=(StorageType value) {
        backing.val = value;
        return *this;
    }
    operator StorageType&() { return backing.val; }
    operator StorageType() const { return backing.val; }
    StorageType operator()() const { return backing.val; }
};

class vm_plugin { // @suppress("Class has a virtual method and non-virtual destructor")
public:
    virtual ~vm_plugin() {}

    virtual bool registration(const char* const version, vm_if& arch) = 0;

    virtual sync_type get_sync() = 0;

    virtual void callback(instr_info_t) = 0;

    virtual void execution_start_callback() {};
};
} // namespace iss

#endif /* DBT_CORE_INCL_ISS_VM_PLUGIN_H_ */
