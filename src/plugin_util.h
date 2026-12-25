/*---------------------------------------------------------
Copyright (c) 2015 Jeff Preshing

This software is provided 'as-is', without any express or implied
warranty. In no event will the authors be held liable for any damages
arising from the use of this software.

Permission is granted to anyone to use this software for any purpose,
including commercial applications, and to alter it and redistribute it
freely, subject to the following restrictions:

1. The origin of this software must not be misrepresented; you must not
claim that you wrote the original software. If you use this software
in a product, an acknowledgement in the product documentation would be
appreciated but is not required.
2. Altered source versions must be plainly marked as such, and must not be
misrepresented as being the original software.
3. This notice may not be removed or altered from any source distribution.
---------------------------------------------------------*/

#ifndef DBT_RISE_PLUGIN_UTIL_H
#define DBT_RISE_PLUGIN_UTIL_H

#include <cassert>

namespace iss::detail {
/**
 * @brief bit field element
 *
 * BitFieldMember<>: Used internally by ADD_BITFIELD_MEMBER macro.
 * The data member is public to simplify compliance with sections 9.0.7 and
 * 9.5.1 of the C++11 standard. The operators reach the word through word(),
 * never through `value`, see below.
 *
 */
template <typename T, int Offset, int Bits> struct BitFieldMember {
    // Layout only: gives the member the size of the word it overlays. Do not access it directly: the compiler may
    // treat `value` of members of different BitFieldMember types as not aliasing and reuse a stale load.
    T value;

private:
    T& word() { return *reinterpret_cast<T*>(this); }
    T word() const { return *reinterpret_cast<T const*>(this); }

public:
    static_assert(Offset + Bits <= static_cast<int>(sizeof(T)) * 8, "Member exceeds bitfield boundaries");
    static_assert(Bits < static_cast<int>(sizeof(T)) * 8, "Can't fill entire bitfield with one member");

    static constexpr T Maximum = (T(1) << Bits) - 1;
    static constexpr T Mask = Maximum << Offset;
    T maximum() const { return Maximum; }
    T one() const { return T(1) << Offset; }

    operator T() const { return (word() >> Offset) & Maximum; }

    BitFieldMember& operator=(T v) {
        assert(v <= Maximum); // v must fit inside the bitfield member
        word() = (word() & ~Mask) | (v << Offset);
        return *this;
    }

    BitFieldMember& operator+=(T v) {
        assert(T(*this) + v <= Maximum); // result must fit inside the bitfield member
        word() += v << Offset;
        return *this;
    }

    BitFieldMember& operator-=(T v) {
        assert(T(*this) >= v); // result must not underflow
        word() -= v << Offset;
        return *this;
    }

    BitFieldMember& operator++() { return *this += 1; }
    BitFieldMember operator++(int) { // postfix form
        BitFieldMember tmp(*this);
        operator++();
        return tmp;
    }
    BitFieldMember& operator--() { return *this -= 1; }
    BitFieldMember operator--(int) { // postfix form
        BitFieldMember tmp(*this);
        operator--();
        return tmp;
    }
};
} // namespace iss::detail

#endif // DBT_RISE_PLUGIN_UTIL_H
