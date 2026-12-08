#pragma once
#include <asmjit/x86.h>
#include <cstdint>

namespace robot_sim::jit {
// Adapted from Rvvm's x86_lowering.cpp: virtual registers, a fresh result,
// and cmp/setcc/movzx for comparisons.
inline bool supports_binary(uint8_t op) {
    return (op >= 0x46 && op <= 0x4f) ||
           (op >= 0x6a && op <= 0x6c) ||
           (op >= 0x71 && op <= 0x78);
}

inline asmjit::x86::Gp emit_binary(asmjit::x86::Compiler& cc, uint8_t op,
                                   asmjit::x86::Gp lhs, asmjit::x86::Gp rhs) {
    const auto dst = cc.new_gp32();
    if (op >= 0x46 && op <= 0x4f) {
        cc.cmp(lhs, rhs);
        switch (op) {
        case 0x46: cc.sete(dst.r8()); break;
        case 0x47: cc.setne(dst.r8()); break;
        case 0x48: cc.setl(dst.r8()); break;
        case 0x49: cc.setb(dst.r8()); break;
        case 0x4a: cc.setg(dst.r8()); break;
        case 0x4b: cc.seta(dst.r8()); break;
        case 0x4c: cc.setle(dst.r8()); break;
        case 0x4d: cc.setbe(dst.r8()); break;
        case 0x4e: cc.setge(dst.r8()); break;
        case 0x4f: cc.setae(dst.r8()); break;
        }
        cc.movzx(dst, dst.r8());
        return dst;
    }
    cc.mov(dst, lhs);
    switch (op) {
    case 0x6a: cc.add(dst, rhs); break;
    case 0x6b: cc.sub(dst, rhs); break;
    case 0x6c: cc.imul(dst, rhs); break;
    case 0x71: cc.and_(dst, rhs); break;
    case 0x72: cc.or_(dst, rhs); break;
    case 0x73: cc.xor_(dst, rhs); break;
    default: {
        const auto count = rhs.r8();
        switch (op) {
        case 0x74: cc.shl(dst, count); break;
        case 0x75: cc.sar(dst, count); break;
        case 0x76: cc.shr(dst, count); break;
        case 0x77: cc.rol(dst, count); break;
        case 0x78: cc.ror(dst, count); break;
        }
        break;
    }
    }
    return dst;
}
}
