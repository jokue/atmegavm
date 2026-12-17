#include "vjit.h"
#include "vcpu.h"
#include "vsram.h"

#include <algorithm>
#include <array>
#include <cassert>
#include <cstdio>
#include <cstring>

#if ATMEGAVM_JIT_SUPPORTED
#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#else
#include <sys/mman.h>
#endif
#endif

#if ATMEGAVM_JIT_SUPPORTED
// C-callable helpers invoked from generated x86-64 JIT code.
// Marked noexcept + try/catch because generated JIT frames carry no host unwind metadata.
extern "C" {
static uint32_t jit_helper_fallback_step(vcpu *cpu, uint32_t pc) noexcept {
    try {
        return cpu->step_from_pc(static_cast<uint16_t>(pc));
    } catch (...) {
        cpu->request_jit_break();
        return pc;
    }
}

static uint32_t jit_helper_slow_load(vcpu *cpu, uint32_t addr) noexcept {
    try {
        return cpu->read_data_byte(static_cast<uint16_t>(addr));
    } catch (...) {
        cpu->request_jit_break();
        return 0u;
    }
}

static void jit_helper_slow_store(vcpu *cpu, uint32_t addr, uint32_t val) noexcept {
    try {
        cpu->write_data_byte(static_cast<uint16_t>(addr), static_cast<uint8_t>(val));
    } catch (...) {
        cpu->request_jit_break();
    }
}
}
#endif

namespace {

#if ATMEGAVM_JIT_SUPPORTED

// x86-64 hardware register indices
constexpr uint8_t kRegRax = 0;
constexpr uint8_t kRegRcx = 1;
constexpr uint8_t kRegRdx = 2;
constexpr uint8_t kRegRbx = 3;
constexpr uint8_t kRegRbp = 5;
constexpr uint8_t kRegR8  = 8;
constexpr uint8_t kRegR9  = 9;
constexpr uint8_t kRegR10 = 10;
constexpr uint8_t kRegR11 = 11;
constexpr uint8_t kRegR12 = 12;
constexpr uint8_t kRegR13 = 13;
constexpr uint8_t kRegR14 = 14;
constexpr uint8_t kRegR15 = 15;

// Host register pool available for AVR register/pair caching (5 slots)
constexpr uint8_t kCachePool[5] = {kRegR13, kRegR14, kRegR15, kRegRbp, kRegR9};
constexpr size_t  kMaxCacheSlots = 5;

// Self-contained x86-64 machine code emitter.
// Host register convention inside JIT blocks:
//   R12 = JitContext* (callee-saved on Win64 & SysV)
//   RBX = uint8_t* ram (ctx->ram; callee-saved on Win64 & SysV)
//   R13, R14, R15, RBP, R9 = Host Register Cache for hot AVR registers/pairs
//   R10D, R11D = Self-loop initial & live step budget counters
//   RAX, RCX, RDX, R8 = Scratch registers
//   RSP % 16 == 0 inside block bodies, with 32-byte Win64 shadow space at [rsp+0x00..0x1F]
//   and 24 bytes of spill space at [rsp+0x20..0x37].
class X64Emitter {
public:
    X64Emitter(uint8_t *buf, size_t capacity, size_t &pos)
        : buf_(buf), cap_(capacity), pos_(pos) {}

    uint8_t *cur() const { return buf_ + pos_; }
    size_t remaining() const { return (pos_ < cap_) ? (cap_ - pos_) : 0; }
    bool overflowed() const { return overflow_; }

    void u8(uint8_t b) {
        if (pos_ >= cap_) {
            overflow_ = true;
            return;
        }
        buf_[pos_++] = b;
    }

    void u16(uint16_t v) {
        u8(static_cast<uint8_t>(v & 0xFFu));
        u8(static_cast<uint8_t>((v >> 8u) & 0xFFu));
    }

    void u32(uint32_t v) {
        u8(static_cast<uint8_t>(v & 0xFFu));
        u8(static_cast<uint8_t>((v >> 8u) & 0xFFu));
        u8(static_cast<uint8_t>((v >> 16u) & 0xFFu));
        u8(static_cast<uint8_t>((v >> 24u) & 0xFFu));
    }

    void u64(uint64_t v) {
        u32(static_cast<uint32_t>(v & 0xFFFFFFFFu));
        u32(static_cast<uint32_t>((v >> 32u) & 0xFFFFFFFFu));
    }

    static void patch_rel32(uint8_t *disp32_ptr, uint8_t *target) {
        if (!disp32_ptr || !target) return;
        intptr_t diff = target - (disp32_ptr + 4);
        int32_t rel = static_cast<int32_t>(diff);
        std::memcpy(disp32_ptr, &rel, sizeof(rel));
    }

    void patch_local_rel32(uint8_t *disp32_ptr, uint8_t *target) const {
        if (overflow_ || !disp32_ptr || !target) return;
        if (disp32_ptr < buf_ || static_cast<size_t>(disp32_ptr - buf_) + 4u > cap_) return;
        patch_rel32(disp32_ptr, target);
    }

    void emit_rex(bool w, bool r, bool x, bool b, bool force = false) {
        if (force || w || r || x || b) {
            uint8_t v = 0x40u | (w ? 8u : 0u) | (r ? 4u : 0u) | (x ? 2u : 0u) | (b ? 1u : 0u);
            u8(v);
        }
    }

    // --- Prologue / Epilogue ---
    // Pushes 6 callee-saved GPRs (48 B) + sub rsp, 0x38 (56 B) -> RSP % 16 == 0
    // [rsp+0x00..0x1F]: Win64 shadow space; [rsp+0x20..0x37]: spill slots
    void emit_prologue() {
        u8(0x53);                   // push rbx
        u8(0x55);                   // push rbp
        u8(0x41); u8(0x54);         // push r12
        u8(0x41); u8(0x55);         // push r13
        u8(0x41); u8(0x56);         // push r14
        u8(0x41); u8(0x57);         // push r15
        u8(0x48); u8(0x83); u8(0xEC); u8(0x38); // sub rsp, 0x38
#ifdef _WIN32
        u8(0x49); u8(0x89); u8(0xCC); // mov r12, rcx
#else
        u8(0x49); u8(0x89); u8(0xFC); // mov r12, rdi
#endif
        // mov rbx, [r12 + 0x00] (ctx->ram)
        u8(0x49); u8(0x8B); u8(0x5C); u8(0x24); u8(0x00);
    }

    void emit_epilogue() {
        u8(0x48); u8(0x83); u8(0xC4); u8(0x38); // add rsp, 0x38
        u8(0x41); u8(0x5F);         // pop r15
        u8(0x41); u8(0x5E);         // pop r14
        u8(0x41); u8(0x5D);         // pop r13
        u8(0x41); u8(0x5C);         // pop r12
        u8(0x5D);                   // pop rbp
        u8(0x5B);                   // pop rbx
        u8(0xC3);                   // ret
    }

    // --- Context field ops ([r12 + disp8]) ---
    void mov_ctx_pc_imm32(uint32_t pc) {
        u8(0x41); u8(0xC7); u8(0x44); u8(0x24); u8(0x10); u32(pc);
    }

    void mov_ctx_pc_eax() {
        u8(0x41); u8(0x89); u8(0x44); u8(0x24); u8(0x10);
    }

    void add_ctx_steps_imm8(uint8_t n) {
        u8(0x49); u8(0x83); u8(0x44); u8(0x24); u8(0x18); u8(n);
    }

    void add_ctx_cycles_imm32(uint32_t n) {
        if (n == 0u) return;
        u8(0x49); u8(0x81); u8(0x44); u8(0x24); u8(0x20); u32(n);
    }

    void sub_ctx_budget_imm8(uint8_t n) {
        u8(0x41); u8(0x83); u8(0x6C); u8(0x24); u8(0x14); u8(n);
    }

    // --- Self-loop in-register budget accounting (R10D = initial, R11D = remaining) ---
    void load_loop_budget() {
        // mov r11d, dword ptr [r12 + 0x14]
        u8(0x45); u8(0x8B); u8(0x5C); u8(0x24); u8(0x14);
        // mov r10d, r11d
        u8(0x45); u8(0x89); u8(0xDA);
    }

    void sub_loop_budget_imm8(uint8_t n) {
        // sub r11d, imm8
        u8(0x41); u8(0x83); u8(0xEB); u8(n);
    }

    void commit_loop_budget(uint8_t block_steps, uint32_t taken_cycles, uint8_t fallthrough_adjust) {
        // eax = r10d - r11d (zero-extended to rax), steps_run += rax, ctx->budget = r11d
        u8(0x44); u8(0x89); u8(0xD0);                   // mov eax, r10d
        u8(0x44); u8(0x29); u8(0xD8);                   // sub eax, r11d
        u8(0x49); u8(0x01); u8(0x44); u8(0x24); u8(0x18); // add qword ptr [r12 + 0x18], rax
        u8(0x45); u8(0x89); u8(0x5C); u8(0x24); u8(0x14); // mov dword ptr [r12 + 0x14], r11d
        // Convert exact steps into exact AVR cycles once on loop exit: (steps / block_steps) * taken_cycles - adj
        if (taken_cycles != block_steps) {
            u8(0x31); u8(0xD2);                               // xor edx, edx
            u8(0xB9); u32(block_steps);                       // mov ecx, block_steps
            u8(0xF7); u8(0xF1);                               // div ecx
            u8(0x48); u8(0x69); u8(0xC0); u32(taken_cycles);  // imul rax, rax, taken_cycles (64-bit)
        }
        if (fallthrough_adjust != 0u) {
            u8(0x48); u8(0x83); u8(0xE8); u8(fallthrough_adjust); // sub rax, adj (64-bit)
        }
        u8(0x49); u8(0x01); u8(0x44); u8(0x24); u8(0x20); // add qword ptr [r12 + 0x20], rax
    }

    void spill_eax_slot() {
        u8(0x89); u8(0x44); u8(0x24); u8(0x30); // mov [rsp + 0x30], eax
    }

    void restore_eax_slot() {
        u8(0x8B); u8(0x44); u8(0x24); u8(0x30); // mov eax, [rsp + 0x30]
    }

    void spill_loop_budget() {
        u8(0x44); u8(0x89); u8(0x54); u8(0x24); u8(0x20); // mov [rsp + 0x20], r10d
        u8(0x44); u8(0x89); u8(0x5C); u8(0x24); u8(0x28); // mov [rsp + 0x28], r11d
    }

    void restore_loop_budget() {
        u8(0x44); u8(0x8B); u8(0x54); u8(0x24); u8(0x20); // mov r10d, [rsp + 0x20]
        u8(0x44); u8(0x8B); u8(0x5C); u8(0x24); u8(0x28); // mov r11d, [rsp + 0x28]
        // If a slow-path helper called request_jit_break() (ctx->budget <= 0), shift both
        // r10d and r11d down by r11d so (r10d - r11d) stays exact while the loop exits
        // immediately after the current iteration. Preserves EAX (slow-load return value).
        u8(0x41); u8(0x83); u8(0x7C); u8(0x24); u8(0x14); u8(0x00); // cmp dword ptr [r12 + 0x14], 0
        u8(0x7F); u8(0x06);                                         // jg +6
        u8(0x45); u8(0x29); u8(0xDA);                               // sub r10d, r11d
        u8(0x45); u8(0x31); u8(0xDB);                               // xor r11d, r11d
    }

    // --- General register / RAM movement (ZERO EFLAGS modified!) ---
    void mov_r8_ram(uint8_t dst, uint8_t off) {
        emit_rex(false, dst >= 8, false, false, dst >= 4);
        u8(0x8A);
        u8(static_cast<uint8_t>(0x40u | ((dst & 7u) << 3u) | 3u));
        u8(off);
    }

    void mov_ram_r8(uint8_t off, uint8_t src) {
        emit_rex(false, src >= 8, false, false, src >= 4);
        u8(0x88);
        u8(static_cast<uint8_t>(0x40u | ((src & 7u) << 3u) | 3u));
        u8(off);
    }

    void mov_ram_imm8(uint8_t off, uint8_t imm) {
        u8(0xC6); u8(0x43); u8(off); u8(imm);
    }

    void mov_r8_imm8(uint8_t dst, uint8_t imm) {
        emit_rex(false, false, false, dst >= 8, dst >= 4);
        u8(static_cast<uint8_t>(0xB0u | (dst & 7u)));
        u8(imm);
    }

    void mov_r8_r8(uint8_t dst, uint8_t src) {
        if (dst == src) return;
        emit_rex(false, src >= 8, false, dst >= 8, dst >= 4 || src >= 4);
        u8(0x88);
        u8(static_cast<uint8_t>(0xC0u | ((src & 7u) << 3u) | (dst & 7u)));
    }

    void movzx_r32_ram16(uint8_t dst, uint8_t off) {
        emit_rex(false, dst >= 8, false, false);
        u8(0x0F); u8(0xB7);
        u8(static_cast<uint8_t>(0x40u | ((dst & 7u) << 3u) | 3u));
        u8(off);
    }

    void mov_ram16_r16(uint8_t off, uint8_t src) {
        u8(0x66);
        emit_rex(false, src >= 8, false, false);
        u8(0x89);
        u8(static_cast<uint8_t>(0x40u | ((src & 7u) << 3u) | 3u));
        u8(off);
    }

    void mov_r16_r16(uint8_t dst, uint8_t src) {
        if (dst == src) return;
        u8(0x66);
        emit_rex(false, src >= 8, false, dst >= 8);
        u8(0x89);
        u8(static_cast<uint8_t>(0xC0u | ((src & 7u) << 3u) | (dst & 7u)));
    }

    void movzx_r32_r16(uint8_t dst, uint8_t src) {
        emit_rex(false, dst >= 8, false, src >= 8);
        u8(0x0F); u8(0xB7);
        u8(static_cast<uint8_t>(0xC0u | ((dst & 7u) << 3u) | (src & 7u)));
    }

    // Legacy high-byte register transfers (NO REX, ZERO EFLAGS modified!)
    void mov_al_ch() { u8(0x88); u8(0xE8); }
    void mov_dl_ch() { u8(0x88); u8(0xEA); }
    void mov_ch_al() { u8(0x88); u8(0xC5); }
    void mov_ch_dl() { u8(0x88); u8(0xD5); }
    void mov_ch_imm8(uint8_t imm) { u8(0xB5); u8(imm); }
    void mov_ah_dl() { u8(0x88); u8(0xD4); }
    void mov_dl_ah() { u8(0x88); u8(0xE2); }

    // Indexed SRAM access: [rbx + rax]
    void mov_r8_ram_rax(uint8_t dst) {
        emit_rex(false, dst >= 8, false, false, dst >= 4);
        u8(0x8A);
        u8(static_cast<uint8_t>(0x04u | ((dst & 7u) << 3u)));
        u8(0x03);
    }

    void mov_ram_rax_r8(uint8_t src) {
        emit_rex(false, src >= 8, false, false, src >= 4);
        u8(0x88);
        u8(static_cast<uint8_t>(0x04u | ((src & 7u) << 3u)));
        u8(0x03);
    }

    void test_ram_imm8(uint8_t off, uint8_t imm) { u8(0xF6); u8(0x43); u8(off); u8(imm); }

    // Fast single-compare SRAM range check: sets flags for (uint32_t)(eax - sram_start) vs sram_size
    void cmp_eax_sram_bounds(uint32_t sram_start, uint32_t sram_size) {
        int32_t neg = -static_cast<int32_t>(sram_start);
        if (neg >= -128 && neg <= 127) {
            u8(0x8D); u8(0x48); u8(static_cast<uint8_t>(neg));          // lea ecx, [rax + disp8]
        } else {
            u8(0x8D); u8(0x88); u32(static_cast<uint32_t>(neg));        // lea ecx, [rax + disp32]
        }
        u8(0x81); u8(0xF9); u32(sram_size);                             // cmp ecx, sram_size
    }

    // --- Load AVR Carry into x86 CF (clobbers DL; preserves AL & all cached regs) ---
    void load_avr_carry_to_cf() {
        mov_r8_ram(kRegRdx, 0x5Fu); // dl = SREG
        u8(0xD0); u8(0xEA);         // shr dl, 1 -> bit 0 (C) into CF
    }

    // --- General 8-bit register-register ALU ops ---
    // opcodes: ADD=0x00, OR=0x08, ADC=0x10, SBB=0x18, AND=0x20, SUB=0x28, XOR=0x30, CMP=0x38
    void alu_r8_r8(uint8_t opcode, uint8_t dst, uint8_t src) {
        emit_rex(false, src >= 8, false, dst >= 8, dst >= 4 || src >= 4);
        u8(opcode);
        u8(static_cast<uint8_t>(0xC0u | ((src & 7u) << 3u) | (dst & 7u)));
    }

    // General 8-bit register-immediate ALU ops
    // ext: ADD=0, OR=1, ADC=2, SBB=3, AND=4, SUB=5, XOR=6, CMP=7
    void alu_r8_imm8(uint8_t ext, uint8_t dst, uint8_t imm) {
        emit_rex(false, false, false, dst >= 8, dst >= 4);
        u8(0x80);
        u8(static_cast<uint8_t>(0xC0u | ((ext & 7u) << 3u) | (dst & 7u)));
        u8(imm);
    }

    // General 8-bit unary ALU ops
    void inc_r8(uint8_t dst) {
        emit_rex(false, false, false, dst >= 8, dst >= 4);
        u8(0xFE); u8(static_cast<uint8_t>(0xC0u | (dst & 7u)));
    }
    void dec_r8(uint8_t dst) {
        emit_rex(false, false, false, dst >= 8, dst >= 4);
        u8(0xFE); u8(static_cast<uint8_t>(0xC8u | (dst & 7u)));
    }
    void not_r8(uint8_t dst) {
        emit_rex(false, false, false, dst >= 8, dst >= 4);
        u8(0xF6); u8(static_cast<uint8_t>(0xD0u | (dst & 7u)));
    }
    void neg_r8(uint8_t dst) {
        emit_rex(false, false, false, dst >= 8, dst >= 4);
        u8(0xF6); u8(static_cast<uint8_t>(0xD8u | (dst & 7u)));
    }
    void shr_r8_1(uint8_t dst) {
        emit_rex(false, false, false, dst >= 8, dst >= 4);
        u8(0xD0); u8(static_cast<uint8_t>(0xE8u | (dst & 7u)));
    }
    void sar_r8_1(uint8_t dst) {
        emit_rex(false, false, false, dst >= 8, dst >= 4);
        u8(0xD0); u8(static_cast<uint8_t>(0xF8u | (dst & 7u)));
    }
    void rcr_r8_1(uint8_t dst) {
        emit_rex(false, false, false, dst >= 8, dst >= 4);
        u8(0xD0); u8(static_cast<uint8_t>(0xD8u | (dst & 7u)));
    }
    void test_r8_r8(uint8_t dst) {
        emit_rex(false, dst >= 8, false, dst >= 8, dst >= 4);
        u8(0x84);
        u8(static_cast<uint8_t>(0xC0u | ((dst & 7u) << 3u) | (dst & 7u)));
    }

    // 16-bit register immediate ADD/SUB (imm in 0..63, sign-extended imm8)
    void add_r16_imm8(uint8_t dst, uint8_t k) {
        assert(k <= 63u);
        u8(0x66);
        emit_rex(false, false, false, dst >= 8);
        u8(0x83);
        u8(static_cast<uint8_t>(0xC0u | (dst & 7u)));
        u8(k);
    }

    void sub_r16_imm8(uint8_t dst, uint8_t k) {
        assert(k <= 63u);
        u8(0x66);
        emit_rex(false, false, false, dst >= 8);
        u8(0x83);
        u8(static_cast<uint8_t>(0xE8u | (dst & 7u)));
        u8(k);
    }

    void xor_eax_eax() { u8(0x31); u8(0xC0); }

    // --- Control flow ---
    uint8_t *jmp_rel32(uint8_t *target = nullptr) {
        u8(0xE9);
        uint8_t *patch = cur();
        u32(0);
        if (target) patch_local_rel32(patch, target);
        return patch;
    }

    uint8_t *jcc_rel32(uint8_t cc_second_byte, uint8_t *target = nullptr) {
        u8(0x0F); u8(cc_second_byte);
        uint8_t *patch = cur();
        u32(0);
        if (target) patch_local_rel32(patch, target);
        return patch;
    }

    uint8_t *jz_rel32(uint8_t *t = nullptr)  { return jcc_rel32(0x84, t); }
    uint8_t *jnz_rel32(uint8_t *t = nullptr) { return jcc_rel32(0x85, t); }
    uint8_t *jae_rel32(uint8_t *t = nullptr) { return jcc_rel32(0x83, t); }
    uint8_t *jle_rel32(uint8_t *t = nullptr) { return jcc_rel32(0x8E, t); }

    // --- Calls to C++ helpers ---
    void call_imm64(void *fn) {
        u8(0x48); u8(0xB8); u64(reinterpret_cast<uint64_t>(fn)); // mov rax, fn
        u8(0xFF); u8(0xD0);                                      // call rax
    }

    void emit_call_fallback_step(uint16_t pc) {
#ifdef _WIN32
        u8(0x49); u8(0x8B); u8(0x4C); u8(0x24); u8(0x08); // mov rcx, [r12 + 0x08] (cpu)
        u8(0xBA); u32(pc);                                // mov edx, pc
#else
        u8(0x49); u8(0x8B); u8(0x7C); u8(0x24); u8(0x08); // mov rdi, [r12 + 0x08] (cpu)
        u8(0xBE); u32(pc);                                // mov esi, pc
#endif
        call_imm64(reinterpret_cast<void *>(&jit_helper_fallback_step));
    }

    // Assumes eax = addr; returns loaded byte in al
    void emit_call_slow_load() {
#ifdef _WIN32
        u8(0x89); u8(0xC2);                               // mov edx, eax
        u8(0x49); u8(0x8B); u8(0x4C); u8(0x24); u8(0x08); // mov rcx, [r12 + 0x08]
#else
        u8(0x89); u8(0xC6);                               // mov esi, eax
        u8(0x49); u8(0x8B); u8(0x7C); u8(0x24); u8(0x08); // mov rdi, [r12 + 0x08]
#endif
        call_imm64(reinterpret_cast<void *>(&jit_helper_slow_load));
    }

    // Assumes eax = addr, dl = val
    void emit_call_slow_store() {
#ifdef _WIN32
        u8(0x44); u8(0x0F); u8(0xB6); u8(0xC2);           // movzx r8d, dl
        u8(0x89); u8(0xC2);                               // mov edx, eax
        u8(0x49); u8(0x8B); u8(0x4C); u8(0x24); u8(0x08); // mov rcx, [r12 + 0x08]
#else
        u8(0x0F); u8(0xB6); u8(0xD2);                     // movzx edx, dl
        u8(0x89); u8(0xC6);                               // mov esi, eax
        u8(0x49); u8(0x8B); u8(0x7C); u8(0x24); u8(0x08); // mov rdi, [r12 + 0x08]
#endif
        call_imm64(reinterpret_cast<void *>(&jit_helper_slow_store));
    }

    // --- Exact AVR SREG materializers (clobber EAX, ECX, EDX, R8 only; preserve all cached regs!) ---
    void emit_save_arith_flags(bool with_h, bool with_c, bool sticky_z) {
        u8(0x0F); u8(0x90); u8(0xC1);             // seto cl (V in bit 0)
        u8(0x9F);                                 // lahf (AH = SF:ZF:0:AF:0:PF:1:CF)
        u8(0x0F); u8(0xB6); u8(0xD4);             // movzx edx, ah

        if (with_c) {
            u8(0x89); u8(0xD0);                   // mov eax, edx
            u8(0x83); u8(0xE0); u8(0x01);         // and eax, 1 -> C (bit 0)
        } else {
            u8(0x31); u8(0xC0);                   // xor eax, eax
        }

        u8(0x41); u8(0x89); u8(0xD0);             // mov r8d, edx
        u8(0x41); u8(0xC1); u8(0xE8); u8(0x05);   // shr r8d, 5
        u8(0x41); u8(0x83); u8(0xE0); u8(0x06);   // and r8d, 6 -> N(2) | Z(1)
        u8(0x44); u8(0x09); u8(0xC0);             // or eax, r8d

        if (with_h) {
            u8(0x41); u8(0x89); u8(0xD0);         // mov r8d, edx
            u8(0x41); u8(0x83); u8(0xE0); u8(0x10); // and r8d, 0x10
            u8(0x45); u8(0x01); u8(0xC0);         // add r8d, r8d -> H (bit 5)
            u8(0x44); u8(0x09); u8(0xC0);         // or eax, r8d
        }

        u8(0x0F); u8(0xB6); u8(0xC9);             // movzx ecx, cl
        u8(0xC1); u8(0xE1); u8(0x03);             // shl ecx, 3 -> V (bit 3)
        u8(0x09); u8(0xC8);                       // or eax, ecx

        // S (bit 4) = N (bit 2) ^ V (bit 3)
        u8(0x41); u8(0x89); u8(0xC0);             // mov r8d, eax
        u8(0x41); u8(0xC1); u8(0xE0); u8(0x02);   // shl r8d, 2
        u8(0x89); u8(0xC1);                       // mov ecx, eax
        u8(0xD1); u8(0xE1);                       // shl ecx, 1
        u8(0x41); u8(0x31); u8(0xC8);             // xor r8d, ecx
        u8(0x41); u8(0x83); u8(0xE0); u8(0x10);   // and r8d, 0x10
        u8(0x44); u8(0x09); u8(0xC0);             // or eax, r8d

        mov_r8_ram(kRegRdx, 0x5Fu);               // dl = old SREG
        if (sticky_z) {
            u8(0x88); u8(0xD1);                   // mov cl, dl
            u8(0x80); u8(0xC9); u8(0xFD);         // or cl, 0xFD
            u8(0x20); u8(0xC8);                   // and al, cl
        }

        uint8_t preserve_mask = with_h ? 0xC0u : (with_c ? 0xE0u : 0xE1u);
        u8(0x80); u8(0xE2); u8(preserve_mask);    // and dl, preserve_mask
        u8(0x08); u8(0xC2);                       // or dl, al
        mov_ram_r8(0x5Fu, kRegRdx);               // [rbx + 0x5F] = dl
    }

    void emit_save_logic_flags(bool set_c_one) {
        u8(0x9F);                                 // lahf
        u8(0x0F); u8(0xB6); u8(0xC4);             // movzx eax, ah
        u8(0xC1); u8(0xE8); u8(0x05);             // shr eax, 5
        u8(0x83); u8(0xE0); u8(0x06);             // and eax, 0x06 -> N(2) | Z(1)
        u8(0x89); u8(0xC1);                       // mov ecx, eax
        u8(0xC1); u8(0xE1); u8(0x02);             // shl ecx, 2 -> S(4) = N(2)
        u8(0x83); u8(0xE1); u8(0x10);             // and ecx, 0x10
        u8(0x09); u8(0xC8);                       // or eax, ecx
        if (set_c_one) {
            u8(0x0C); u8(0x01);                   // or al, 1 -> C = 1
        }
        mov_r8_ram(kRegRdx, 0x5Fu);
        u8(0x80); u8(0xE2); u8(set_c_one ? 0xE0u : 0xE1u);
        u8(0x08); u8(0xC2);
        mov_ram_r8(0x5Fu, kRegRdx);
    }

    void emit_save_shift_flags() {
        u8(0x9F);                                 // lahf
        u8(0x0F); u8(0xB6); u8(0xC4);             // movzx eax, ah
        u8(0xC1); u8(0xE8); u8(0x05);             // shr eax, 5
        u8(0x83); u8(0xE0); u8(0x06);             // and eax, 0x06 -> N(2) | Z(1)

        u8(0x0F); u8(0xB6); u8(0xC9);             // movzx ecx, cl (C in bit 0)
        u8(0x09); u8(0xC8);                       // or eax, ecx

        u8(0x41); u8(0x89); u8(0xC8);             // mov r8d, ecx
        u8(0x41); u8(0xC1); u8(0xE0); u8(0x04);   // shl r8d, 4 -> S(4) = C
        u8(0x44); u8(0x09); u8(0xC0);             // or eax, r8d

        u8(0x41); u8(0x89); u8(0xC0);             // mov r8d, eax
        u8(0x41); u8(0xD1); u8(0xE0);             // shl r8d, 1
        u8(0xC1); u8(0xE1); u8(0x03);             // shl ecx, 3
        u8(0x41); u8(0x31); u8(0xC8);             // xor r8d, ecx
        u8(0x41); u8(0x83); u8(0xE0); u8(0x08);   // and r8d, 0x08 -> V(3)
        u8(0x44); u8(0x09); u8(0xC0);             // or eax, r8d

        mov_r8_ram(kRegRdx, 0x5Fu);
        u8(0x80); u8(0xE2); u8(0xE0);             // preserve I, T, H
        u8(0x08); u8(0xC2);
        mov_ram_r8(0x5Fu, kRegRdx);
    }

private:
    uint8_t *buf_;
    size_t cap_;
    size_t &pos_;
    bool overflow_ = false;
};

// SREG bit masks
constexpr uint8_t kFlagC = 1u << 0u;
constexpr uint8_t kFlagZ = 1u << 1u;
constexpr uint8_t kFlagN = 1u << 2u;
constexpr uint8_t kFlagV = 1u << 3u;
constexpr uint8_t kFlagS = 1u << 4u;
constexpr uint8_t kFlagH = 1u << 5u;

enum class AvrOpKind {
    Fallback,
    FallbackControlFlow,
    Nop,
    Ldi,
    Mov,
    Movw,
    Add,
    Adc,
    Sub,
    Subi,
    Sbc,
    Sbci,
    Adiw,
    Sbiw,
    Inc,
    Dec,
    And,
    Andi,
    Or,
    Ori,
    Eor,
    Cp,
    Cpi,
    Cpc,
    Com,
    Neg,
    Lsr,
    Asr,
    Ror,
    LddYZ,
    StdYZ,
    Push,
    Pop,
    Rjmp,
    Jmp,
    Breq,
    Brne,
    BrcsBrcc,
    Brpl,
    Brlt,
    Brge,
    BrbsBrbc,
};

struct DecodedAvr {
    uint16_t pc = 0;
    uint16_t inst = 0;
    uint16_t word2 = 0;
    uint8_t  words = 1;
    AvrOpKind kind = AvrOpKind::Fallback;
    uint8_t  reads_flags = 0xFFu;
    uint8_t  writes_flags = 0x00u;
    bool     ends_block = false;
};

inline int16_t jit_sign_extend_12(uint16_t val) {
    val &= 0x0FFFu;
    return (val & 0x0800u) ? static_cast<int16_t>(val | 0xF000u) : static_cast<int16_t>(val);
}
inline int8_t jit_sign_extend_7(uint16_t val) {
    val &= 0x007Fu;
    return (val & 0x0040u) ? static_cast<int8_t>(val | 0x80u) : static_cast<int8_t>(val);
}

inline uint8_t dec_r_addr(uint16_t inst) {
    return static_cast<uint8_t>((inst & 0x0Fu) | ((inst >> 5u) & 0x10u));
}
inline uint8_t dec_d_addr(uint16_t inst) {
    return static_cast<uint8_t>((inst >> 4u) & 0x1Fu);
}
inline uint8_t dec_d_hi(uint16_t inst) {
    return static_cast<uint8_t>(((inst >> 4u) & 0x0Fu) + 16u);
}
inline uint8_t dec_k_imm(uint16_t inst) {
    return static_cast<uint8_t>((inst & 0x0Fu) | ((inst >> 4u) & 0xF0u));
}
inline uint8_t dec_word_dst(uint16_t inst) {
    static constexpr uint8_t kWordRegs[4] = {24, 26, 28, 30};
    return kWordRegs[(inst >> 4u) & 0x3u];
}
inline uint8_t dec_word_k(uint16_t inst) {
    return static_cast<uint8_t>((inst & 0x0Fu) | ((inst >> 2u) & 0x30u));
}
inline uint8_t dec_yz_reg(uint16_t inst) {
    return ((inst & 0x8u) != 0u) ? 28u : 30u;
}
inline uint8_t dec_yz_q(uint16_t inst) {
    return static_cast<uint8_t>((inst & 0x07u) | ((inst & 0x0C00u) >> 7u) | ((inst & 0x2000u) >> 8u));
}

bool is_cond_branch(AvrOpKind k) {
    switch (k) {
        case AvrOpKind::Breq:
        case AvrOpKind::Brne:
        case AvrOpKind::BrcsBrcc:
        case AvrOpKind::Brpl:
        case AvrOpKind::Brlt:
        case AvrOpKind::Brge:
        case AvrOpKind::BrbsBrbc:
            return true;
        default:
            return false;
    }
}

// Can `prod` be macro-fused directly with conditional branch `br` using x86 EFLAGS?
bool can_fuse_alu_branch(const DecodedAvr &prod, const DecodedAvr &br) {
    if (!is_cond_branch(br.kind)) return false;
    if (br.kind == AvrOpKind::BrbsBrbc && (br.inst & 7u) >= 5u) {
        return false; // H, T, I have no direct x86 Jcc condition
    }
    // Producer must write every flag the branch depends on!
    if ((prod.writes_flags & br.reads_flags) != br.reads_flags) return false;
    switch (prod.kind) {
        case AvrOpKind::Add:
        case AvrOpKind::Adc:
        case AvrOpKind::Sub:
        case AvrOpKind::Subi:
        case AvrOpKind::Cp:
        case AvrOpKind::Cpi:
        case AvrOpKind::Adiw:
        case AvrOpKind::Sbiw:
        case AvrOpKind::Inc:
        case AvrOpKind::Dec:
        case AvrOpKind::And:
        case AvrOpKind::Andi:
        case AvrOpKind::Or:
        case AvrOpKind::Ori:
        case AvrOpKind::Eor:
        case AvrOpKind::Neg:
            return true;
        default:
            return false;
    }
}

// Returns the x86-64 `0F <cc>` opcode byte for a fused conditional branch.
uint8_t x86_jcc_for_branch(const DecodedAvr &br) {
    switch (br.kind) {
        case AvrOpKind::Breq:     return 0x84u; // jz
        case AvrOpKind::Brne:     return 0x85u; // jnz
        case AvrOpKind::BrcsBrcc: return ((br.inst & 0x400u) == 0u) ? 0x82u : 0x83u; // jb / jae
        case AvrOpKind::Brpl:     return 0x89u; // jns
        case AvrOpKind::Brlt:     return 0x8Cu; // jl  (SF != OF == S)
        case AvrOpKind::Brge:     return 0x8Du; // jge (SF == OF == !S)
        case AvrOpKind::BrbsBrbc: {
            bool clear = (br.inst & 0x400u) != 0u;
            switch (br.inst & 7u) {
                case 0: return clear ? 0x83u : 0x82u; // C: jae / jb
                case 1: return clear ? 0x85u : 0x84u; // Z: jnz / jz
                case 2: return clear ? 0x89u : 0x88u; // N: jns / js
                case 3: return clear ? 0x81u : 0x80u; // V: jno / jo
                case 4: return clear ? 0x8Du : 0x8Cu; // S: jge / jl
                default: return 0x84u;
            }
        }
        default:                  return 0x84u;
    }
}

// Can `prod` pass x86 CF directly into `cons` (`Adc` or `Ror`) without writing SREG?
bool can_pass_cf(const DecodedAvr &prod, const DecodedAvr &cons, uint8_t prod_needed_flags) {
    if (prod_needed_flags != kFlagC) return false;
    if (cons.kind != AvrOpKind::Adc && cons.kind != AvrOpKind::Ror) return false;
    switch (prod.kind) {
        case AvrOpKind::Add:
        case AvrOpKind::Adc:
        case AvrOpKind::Sub:
        case AvrOpKind::Subi:
        case AvrOpKind::Adiw:
        case AvrOpKind::Sbiw:
        case AvrOpKind::Neg:
            return true;
        default:
            return false;
    }
}

// Per-block Host Register Cache table (maps up to 5 disjoint AVR 8-bit regs or 16-bit pairs to host GPRs)
struct CacheSlot {
    uint8_t host_reg = 0;
    uint8_t avr_reg = 0;      // 0..31 (even if is_word)
    bool    is_word = false;
    bool    ever_written = false;
};

struct RegCache {
    CacheSlot slots[kMaxCacheSlots]{};
    size_t count = 0;

    // Lookup helpers
    int find_byte_slot(uint8_t r) const {
        for (size_t i = 0; i < count; ++i) {
            if (!slots[i].is_word && slots[i].avr_reg == r) return static_cast<int>(i);
        }
        return -1;
    }

    // Returns slot index if r is the low or high byte of a cached 16-bit word pair
    int find_pair_containing(uint8_t r, bool &is_high) const {
        for (size_t i = 0; i < count; ++i) {
            if (slots[i].is_word && (slots[i].avr_reg == r || slots[i].avr_reg + 1u == r)) {
                is_high = (r == slots[i].avr_reg + 1u);
                return static_cast<int>(i);
            }
        }
        return -1;
    }

    int find_word_slot(uint8_t pair_even) const {
        for (size_t i = 0; i < count; ++i) {
            if (slots[i].is_word && slots[i].avr_reg == pair_even) return static_cast<int>(i);
        }
        return -1;
    }

    // Returns host register index if AVR byte `r` is directly usable as an x86 r8
    // (either an 8-bit slot OR the low byte of a 16-bit word slot), else -1.
    int direct_r8(uint8_t r) const {
        int bs = find_byte_slot(r);
        if (bs >= 0) return slots[bs].host_reg;
        bool is_hi = false;
        int ps = find_pair_containing(r, is_hi);
        if (ps >= 0 && !is_hi) return slots[ps].host_reg;
        return -1;
    }

    // Build an optimal disjoint allocation for `insns`
    static RegCache build(const std::vector<DecodedAvr> &insns, bool is_self_loop) {
        int byte_score[32]{};
        int word_score[32]{};
        bool written[32]{};

        auto rd_b = [&](uint8_t r) { byte_score[r] += 1; };
        auto wr_b = [&](uint8_t r) { byte_score[r] += 1; written[r] = true; };
        auto rw_b = [&](uint8_t r) { byte_score[r] += 2; written[r] = true; };
        auto rd_w = [&](uint8_t p) { word_score[p] += 3; };
        auto wr_w = [&](uint8_t p) { word_score[p] += 3; written[p] = true; written[p + 1] = true; };
        auto rw_w = [&](uint8_t p) { word_score[p] += 5; written[p] = true; written[p + 1] = true; };

        for (const auto &d : insns) {
            uint16_t inst = d.inst;
            switch (d.kind) {
                case AvrOpKind::Ldi:  wr_b(dec_d_hi(inst)); break;
                case AvrOpKind::Mov:  rd_b(dec_r_addr(inst)); wr_b(dec_d_addr(inst)); break;
                case AvrOpKind::Movw:
                    rd_w(static_cast<uint8_t>((inst & 0x0Fu) << 1u));
                    wr_w(static_cast<uint8_t>(((inst >> 4u) & 0x0Fu) << 1u));
                    break;
                case AvrOpKind::Add:
                case AvrOpKind::Adc:
                case AvrOpKind::Sub:
                case AvrOpKind::Sbc:
                case AvrOpKind::And:
                case AvrOpKind::Or:
                case AvrOpKind::Eor:
                    rw_b(dec_d_addr(inst)); rd_b(dec_r_addr(inst)); break;
                case AvrOpKind::Subi:
                case AvrOpKind::Sbci:
                case AvrOpKind::Andi:
                case AvrOpKind::Ori:
                    rw_b(dec_d_hi(inst)); break;
                case AvrOpKind::Cp:
                case AvrOpKind::Cpc:
                    rd_b(dec_d_addr(inst)); rd_b(dec_r_addr(inst)); break;
                case AvrOpKind::Cpi:
                    rd_b(dec_d_hi(inst)); break;
                case AvrOpKind::Adiw:
                case AvrOpKind::Sbiw:
                    rw_w(dec_word_dst(inst)); break;
                case AvrOpKind::Inc:
                case AvrOpKind::Dec:
                case AvrOpKind::Com:
                case AvrOpKind::Neg:
                case AvrOpKind::Lsr:
                case AvrOpKind::Asr:
                case AvrOpKind::Ror:
                    rw_b(dec_d_addr(inst)); break;
                case AvrOpKind::LddYZ:
                    rd_w(dec_yz_reg(inst)); wr_b(dec_d_addr(inst)); break;
                case AvrOpKind::StdYZ:
                    rd_w(dec_yz_reg(inst)); rd_b(dec_d_addr(inst)); break;
                case AvrOpKind::Push:
                    rd_b(dec_d_addr(inst)); break;
                case AvrOpKind::Pop:
                    wr_b(dec_d_addr(inst)); break;
                default:
                    break;
            }
        }

        struct Candidate {
            uint8_t avr_reg;
            bool is_word;
            int score;
        };
        std::vector<Candidate> cands;
        const int min_score = is_self_loop ? 1 : 2;

        for (uint8_t p = 0; p < 32; p = static_cast<uint8_t>(p + 2)) {
            if (word_score[p] > 0) {
                int s = word_score[p] + byte_score[p] + byte_score[p + 1];
                if (s >= min_score) cands.push_back({p, true, s});
            }
        }
        for (uint8_t r = 0; r < 32; ++r) {
            if (byte_score[r] >= min_score) {
                cands.push_back({r, false, byte_score[r]});
            }
        }

        std::stable_sort(cands.begin(), cands.end(), [](const Candidate &a, const Candidate &b) {
            return a.score > b.score;
        });

        RegCache rc{};
        bool used[32]{};
        for (const auto &c : cands) {
            if (rc.count >= kMaxCacheSlots) break;
            if (c.is_word) {
                if (used[c.avr_reg] || used[c.avr_reg + 1]) continue;
                used[c.avr_reg] = used[c.avr_reg + 1] = true;
                const size_t slot_idx = rc.count++;
                rc.slots[slot_idx] = CacheSlot{
                    kCachePool[slot_idx], c.avr_reg, true,
                    written[c.avr_reg] || written[c.avr_reg + 1]
                };
            } else {
                if (used[c.avr_reg]) continue;
                used[c.avr_reg] = true;
                const size_t slot_idx = rc.count++;
                rc.slots[slot_idx] = CacheSlot{
                    kCachePool[slot_idx], c.avr_reg, false, written[c.avr_reg]
                };
            }
        }
        return rc;
    }

    // --- Codegen helpers (ALL preserve EFLAGS!) ---
    void emit_preload(X64Emitter &e) const {
        for (size_t i = 0; i < count; ++i) {
            if (slots[i].is_word) {
                e.movzx_r32_ram16(slots[i].host_reg, slots[i].avr_reg);
            } else {
                e.mov_r8_ram(slots[i].host_reg, slots[i].avr_reg);
            }
        }
    }

    void emit_flush(X64Emitter &e) const {
        for (size_t i = 0; i < count; ++i) {
            if (!slots[i].ever_written) continue;
            if (slots[i].is_word) {
                e.mov_ram16_r16(slots[i].avr_reg, slots[i].host_reg);
            } else {
                e.mov_ram_r8(slots[i].avr_reg, slots[i].host_reg);
            }
        }
    }

    // Load AVR byte `r` into `al` or `dl` (preserves EFLAGS and the other scratch reg!)
    void load_byte_to(X64Emitter &e, uint8_t dst_scratch, uint8_t r) const {
        assert(dst_scratch == kRegRax || dst_scratch == kRegRdx);
        int bs = find_byte_slot(r);
        if (bs >= 0) {
            e.mov_r8_r8(dst_scratch, slots[bs].host_reg);
            return;
        }
        bool is_hi = false;
        int ps = find_pair_containing(r, is_hi);
        if (ps >= 0) {
            if (!is_hi) {
                e.mov_r8_r8(dst_scratch, slots[ps].host_reg);
            } else {
                e.mov_r16_r16(kRegRcx, slots[ps].host_reg);
                if (dst_scratch == kRegRax) e.mov_al_ch();
                else                        e.mov_dl_ch();
            }
            return;
        }
        e.mov_r8_ram(dst_scratch, r);
    }

    // Store `al` or `dl` into AVR byte `r` (preserves EFLAGS!)
    void store_byte_from(X64Emitter &e, uint8_t r, uint8_t src_scratch) const {
        assert(src_scratch == kRegRax || src_scratch == kRegRdx);
        int bs = find_byte_slot(r);
        if (bs >= 0) {
            e.mov_r8_r8(slots[bs].host_reg, src_scratch);
            return;
        }
        bool is_hi = false;
        int ps = find_pair_containing(r, is_hi);
        if (ps >= 0) {
            if (!is_hi) {
                e.mov_r8_r8(slots[ps].host_reg, src_scratch);
            } else {
                e.mov_r16_r16(kRegRcx, slots[ps].host_reg);
                if (src_scratch == kRegRax) e.mov_ch_al();
                else                        e.mov_ch_dl();
                e.mov_r16_r16(slots[ps].host_reg, kRegRcx);
            }
            return;
        }
        e.mov_ram_r8(r, src_scratch);
    }

    void store_byte_imm(X64Emitter &e, uint8_t r, uint8_t imm) const {
        int bs = find_byte_slot(r);
        if (bs >= 0) {
            e.mov_r8_imm8(slots[bs].host_reg, imm);
            return;
        }
        bool is_hi = false;
        int ps = find_pair_containing(r, is_hi);
        if (ps >= 0) {
            if (!is_hi) {
                e.mov_r8_imm8(slots[ps].host_reg, imm);
            } else {
                e.mov_r16_r16(kRegRcx, slots[ps].host_reg);
                e.mov_ch_imm8(imm);
                e.mov_r16_r16(slots[ps].host_reg, kRegRcx);
            }
            return;
        }
        e.mov_ram_imm8(r, imm);
    }

    // Load 16-bit even AVR pair into zero-extended EAX
    void load_u16_to_eax(X64Emitter &e, uint8_t pair_even) const {
        int ws = find_word_slot(pair_even);
        if (ws >= 0) {
            e.movzx_r32_r16(kRegRax, slots[ws].host_reg);
            return;
        }
        if (find_byte_slot(pair_even) < 0 && find_byte_slot(static_cast<uint8_t>(pair_even + 1u)) < 0) {
            e.movzx_r32_ram16(kRegRax, pair_even);
            return;
        }
        e.xor_eax_eax();
        load_byte_to(e, kRegRdx, static_cast<uint8_t>(pair_even + 1u));
        e.mov_ah_dl();
        load_byte_to(e, kRegRax, pair_even);
    }

    // Store AX into 16-bit even AVR pair (preserves EFLAGS!)
    void store_u16_from_ax(X64Emitter &e, uint8_t pair_even) const {
        int ws = find_word_slot(pair_even);
        if (ws >= 0) {
            e.mov_r16_r16(slots[ws].host_reg, kRegRax);
            return;
        }
        if (find_byte_slot(pair_even) < 0 && find_byte_slot(static_cast<uint8_t>(pair_even + 1u)) < 0) {
            e.mov_ram16_r16(pair_even, kRegRax);
            return;
        }
        e.mov_dl_ah();
        store_byte_from(e, pair_even, kRegRax);
        store_byte_from(e, static_cast<uint8_t>(pair_even + 1u), kRegRdx);
    }
};

DecodedAvr decode_avr(vcpu *cpu, uint16_t pc) {
    DecodedAvr d{};
    d.pc = pc & 0x3FFFu;
    d.inst = cpu->fetch_flash_word(d.pc);
    const uint16_t inst = d.inst;

    auto m = [&](uint16_t mask, uint16_t opc) -> bool {
        return (inst & mask) == opc;
    };

    if (inst == 0x0000u || inst == WDR_OPC) {
        d.kind = AvrOpKind::Nop;
        d.reads_flags = 0; d.writes_flags = 0;
    } else if (inst == SLEEP_OPC || (inst & BSET_BCLR_MASK) == BSET_BCLR_OPC ||
               (inst & IN_OUT_MASK) == IN_OUT_OPC ||
               (inst & SBI_MASK) == SBI_OPC || (inst & CBI_MASK) == CBI_OPC) {
        d.kind = AvrOpKind::FallbackControlFlow;
        d.reads_flags = 0xFFu; d.writes_flags = 0;
        d.ends_block = true;
    } else if (m(JMP_CALL_MASK, JMP_CALL_OPC)) {
        d.words = 2;
        d.word2 = cpu->fetch_flash_word(static_cast<uint16_t>((d.pc + 1u) & 0x3FFFu));
        d.ends_block = true;
        if (inst & 0x2u) {
            d.kind = AvrOpKind::FallbackControlFlow;
            d.reads_flags = 0xFFu; d.writes_flags = 0;
        } else {
            d.kind = AvrOpKind::Jmp;
            d.reads_flags = 0; d.writes_flags = 0;
        }
    } else if (m(LDI_MASK, LDI_OPC)) {
        d.kind = AvrOpKind::Ldi;
        d.reads_flags = 0; d.writes_flags = 0;
    } else if (inst == RET_OPC || inst == RETI_OPC || inst == IJMP_OPC || inst == ICALL_OPC) {
        d.kind = AvrOpKind::FallbackControlFlow;
        d.reads_flags = 0xFFu; d.writes_flags = 0;
        d.ends_block = true;
    } else if (m(RJMP_MASK, RJMP_OPC)) {
        d.kind = AvrOpKind::Rjmp;
        d.reads_flags = 0; d.writes_flags = 0;
        d.ends_block = true;
    } else if (m(RCALL_MASK, RCALL_OPC)) {
        d.kind = AvrOpKind::FallbackControlFlow;
        d.reads_flags = 0xFFu; d.writes_flags = 0;
        d.ends_block = true;
    } else if (m(POP_PUSH_MASK, POP_PUSH_OPC)) {
        if (inst & 0x200u) {
            d.kind = AvrOpKind::Push;
            d.reads_flags = 0; d.writes_flags = 0;
        } else {
            d.kind = AvrOpKind::Pop;
            // POP can read SREG (0x5F) if SP == 0x5E, so keep SREG live before POP
            d.reads_flags = 0xFFu; d.writes_flags = 0;
        }
    } else if (m(MOVW_MASK, MOVW_OPT)) {
        d.kind = AvrOpKind::Movw;
        d.reads_flags = 0; d.writes_flags = 0;
    } else if (m(MOV_MASK, MOV_OPT)) {
        d.kind = AvrOpKind::Mov;
        d.reads_flags = 0; d.writes_flags = 0;
    } else if (m(ADD_MASK, ADD_OPT)) {
        d.kind = AvrOpKind::Add;
        d.reads_flags = 0; d.writes_flags = kFlagH | kFlagS | kFlagV | kFlagN | kFlagZ | kFlagC;
    } else if (m(ADC_MASK, ADC_OPT)) {
        d.kind = AvrOpKind::Adc;
        d.reads_flags = kFlagC; d.writes_flags = kFlagH | kFlagS | kFlagV | kFlagN | kFlagZ | kFlagC;
    } else if (m(SUB_MASK, SUB_OPT)) {
        d.kind = AvrOpKind::Sub;
        d.reads_flags = 0; d.writes_flags = kFlagH | kFlagS | kFlagV | kFlagN | kFlagZ | kFlagC;
    } else if (m(SUBI_MASK, SUBI_OPT)) {
        d.kind = AvrOpKind::Subi;
        d.reads_flags = 0; d.writes_flags = kFlagH | kFlagS | kFlagV | kFlagN | kFlagZ | kFlagC;
    } else if (m(SBC_MASK, SBC_OPT)) {
        d.kind = AvrOpKind::Sbc;
        d.reads_flags = kFlagC | kFlagZ; d.writes_flags = kFlagH | kFlagS | kFlagV | kFlagN | kFlagZ | kFlagC;
    } else if (m(SBCI_MASK, SBCI_OPT)) {
        d.kind = AvrOpKind::Sbci;
        d.reads_flags = kFlagC | kFlagZ; d.writes_flags = kFlagH | kFlagS | kFlagV | kFlagN | kFlagZ | kFlagC;
    } else if (m(ADIW_MASK, ADIW_OPT)) {
        d.kind = AvrOpKind::Adiw;
        d.reads_flags = 0; d.writes_flags = kFlagS | kFlagV | kFlagN | kFlagZ | kFlagC;
    } else if (m(SBIW_MASK, SBIW_OPC)) {
        d.kind = AvrOpKind::Sbiw;
        d.reads_flags = 0; d.writes_flags = kFlagS | kFlagV | kFlagN | kFlagZ | kFlagC;
    } else if (m(INC_MASK, INC_OPC)) {
        d.kind = AvrOpKind::Inc;
        d.reads_flags = 0; d.writes_flags = kFlagS | kFlagV | kFlagN | kFlagZ;
    } else if (m(DEC_MASK, DEC_OPT)) {
        d.kind = AvrOpKind::Dec;
        d.reads_flags = 0; d.writes_flags = kFlagS | kFlagV | kFlagN | kFlagZ;
    } else if (m(AND_MASK, AND_OPT)) {
        d.kind = AvrOpKind::And;
        d.reads_flags = 0; d.writes_flags = kFlagS | kFlagV | kFlagN | kFlagZ;
    } else if (m(ANDI_MASK, ANDI_OPT)) {
        d.kind = AvrOpKind::Andi;
        d.reads_flags = 0; d.writes_flags = kFlagS | kFlagV | kFlagN | kFlagZ;
    } else if (m(OR_MASK, OR_OPT)) {
        d.kind = AvrOpKind::Or;
        d.reads_flags = 0; d.writes_flags = kFlagS | kFlagV | kFlagN | kFlagZ;
    } else if (m(ORI_MASK, ORI_OPC)) {
        d.kind = AvrOpKind::Ori;
        d.reads_flags = 0; d.writes_flags = kFlagS | kFlagV | kFlagN | kFlagZ;
    } else if (m(EOR_MASK, EOR_OPC)) {
        d.kind = AvrOpKind::Eor;
        d.reads_flags = 0; d.writes_flags = kFlagS | kFlagV | kFlagN | kFlagZ;
    } else if (m(CP_MASK, CP_OPT)) {
        d.kind = AvrOpKind::Cp;
        d.reads_flags = 0; d.writes_flags = kFlagH | kFlagS | kFlagV | kFlagN | kFlagZ | kFlagC;
    } else if (m(CPI_MASK, CPI_OPC)) {
        d.kind = AvrOpKind::Cpi;
        d.reads_flags = 0; d.writes_flags = kFlagH | kFlagS | kFlagV | kFlagN | kFlagZ | kFlagC;
    } else if (m(CPC_MASK, CPC_OPC)) {
        d.kind = AvrOpKind::Cpc;
        d.reads_flags = kFlagC | kFlagZ; d.writes_flags = kFlagH | kFlagS | kFlagV | kFlagN | kFlagZ | kFlagC;
    } else if (m(COM_MASK, COM_OPT)) {
        d.kind = AvrOpKind::Com;
        d.reads_flags = 0; d.writes_flags = kFlagS | kFlagV | kFlagN | kFlagZ | kFlagC;
    } else if (m(NEG_MASK, NEG_OPT)) {
        d.kind = AvrOpKind::Neg;
        d.reads_flags = 0; d.writes_flags = kFlagH | kFlagS | kFlagV | kFlagN | kFlagZ | kFlagC;
    } else if (m(LSR_MASK, LSR_OPC)) {
        d.kind = AvrOpKind::Lsr;
        d.reads_flags = 0; d.writes_flags = kFlagS | kFlagV | kFlagN | kFlagZ | kFlagC;
    } else if (m(ASR_MASK, ASR_OPC)) {
        d.kind = AvrOpKind::Asr;
        d.reads_flags = 0; d.writes_flags = kFlagS | kFlagV | kFlagN | kFlagZ | kFlagC;
    } else if (m(ROR_MASK, ROR_OPC)) {
        d.kind = AvrOpKind::Ror;
        d.reads_flags = kFlagC; d.writes_flags = kFlagS | kFlagV | kFlagN | kFlagZ | kFlagC;
    } else if (m(LDD_4_MASK, LDD_4_OPC)) {
        d.kind = AvrOpKind::LddYZ;
        // LDD can alias SREG (0x5F) when Y/Z+q == 0x5F; keep flags live for sound DFE
        d.reads_flags = 0xFFu; d.writes_flags = 0;
    } else if (m(STD_4_MASK, STD_4_OPC)) {
        d.kind = AvrOpKind::StdYZ;
        d.reads_flags = 0; d.writes_flags = 0;
    } else if (m(BREQ_MASK, BREQ_OPT)) {
        d.kind = AvrOpKind::Breq;
        d.reads_flags = kFlagZ; d.writes_flags = 0;
        d.ends_block = true;
    } else if (m(BRNE_MASK, BRNE_OPC)) {
        d.kind = AvrOpKind::Brne;
        d.reads_flags = kFlagZ; d.writes_flags = 0;
        d.ends_block = true;
    } else if (m(BRCS_BRCC_MASK, BRCS_BRCC_OPT)) {
        d.kind = AvrOpKind::BrcsBrcc;
        d.reads_flags = kFlagC; d.writes_flags = 0;
        d.ends_block = true;
    } else if (m(BRPL_MASK, BRPL_OPC)) {
        d.kind = AvrOpKind::Brpl;
        d.reads_flags = kFlagN; d.writes_flags = 0;
        d.ends_block = true;
    } else if (m(BRLT_MASK, BRLT_OPT)) {
        d.kind = AvrOpKind::Brlt;
        d.reads_flags = kFlagS; d.writes_flags = 0;
        d.ends_block = true;
    } else if (m(BRGE_MASK, BRGE_OPT)) {
        d.kind = AvrOpKind::Brge;
        d.reads_flags = kFlagS; d.writes_flags = 0;
        d.ends_block = true;
    } else if (m(BRBS_BRBC_MASK, BRBS_BRBC_OPC)) {
        d.kind = AvrOpKind::BrbsBrbc;
        d.reads_flags = static_cast<uint8_t>(1u << (inst & 7u)); d.writes_flags = 0;
        d.ends_block = true;
    } else if (m(CPSE_MASK, CPSE_OPC) ||
               m(SBIC_MASK, SBIC_OPC) ||
               m(SBIS_MASK, SBIS_OPC) ||
               m(SBRS_MASK, SBRS_OPC) ||
               m(SBRC_MASK, SBRC_OPC)) {
        d.kind = AvrOpKind::FallbackControlFlow;
        d.reads_flags = 0xFFu; d.writes_flags = 0;
        d.ends_block = true;
    } else if (m(STS_MASK, STS_OPC) || m(ST_MASK, ST_OPC) || m(STD_MASK, STD_OPC)) {
        d.kind = AvrOpKind::FallbackControlFlow;
        d.reads_flags = 0xFFu;
        d.writes_flags = 0x00u;
        d.ends_block = true;
        if (m(STS_MASK, STS_OPC)) {
            d.words = 2;
        }
    } else {
        d.kind = AvrOpKind::Fallback;
        d.reads_flags = 0xFFu;
        d.writes_flags = 0x00u;
        if (m(LDS_MASK, LDS_OPC) || m(STS_MASK, STS_OPC)) {
            d.words = 2;
        }
    }

    return d;
}

// Emit ONLY the flag-materialization epilogue for a fuseable producer `d`
void emit_save_flags_for_producer(X64Emitter &e, const DecodedAvr &d) {
    switch (d.kind) {
        case AvrOpKind::Add:
        case AvrOpKind::Adc:
        case AvrOpKind::Sub:
        case AvrOpKind::Subi:
        case AvrOpKind::Cp:
        case AvrOpKind::Cpi:
        case AvrOpKind::Neg:
            e.emit_save_arith_flags(true, true, false);
            break;
        case AvrOpKind::Adiw:
        case AvrOpKind::Sbiw:
            e.emit_save_arith_flags(false, true, false);
            break;
        case AvrOpKind::Inc:
        case AvrOpKind::Dec:
            e.emit_save_arith_flags(false, false, false);
            break;
        case AvrOpKind::And:
        case AvrOpKind::Andi:
        case AvrOpKind::Or:
        case AvrOpKind::Ori:
        case AvrOpKind::Eor:
            e.emit_save_logic_flags(false);
            break;
        default:
            assert(false && "Unexpected fused producer kind");
            break;
    }
}

// Emit the compute body of a fuseable producer `d` (leaving exact x86 EFLAGS live!)
void emit_producer_op(X64Emitter &e, const RegCache &rc, const DecodedAvr &d, bool carry_in_cf) {
    const uint16_t inst = d.inst;

    auto emit_bin_rr = [&](uint8_t x86_op, bool needs_cf, bool write_back) {
        uint8_t dst = dec_d_addr(inst);
        uint8_t src = dec_r_addr(inst);
        int hd = rc.direct_r8(dst);
        int hs = rc.direct_r8(src);

        if (needs_cf && !carry_in_cf) {
            e.load_avr_carry_to_cf();
        }
        if (hd >= 0 && hs >= 0) {
            e.alu_r8_r8(x86_op, static_cast<uint8_t>(hd), static_cast<uint8_t>(hs));
        } else if (hd >= 0) {
            rc.load_byte_to(e, kRegRdx, src);
            e.alu_r8_r8(x86_op, static_cast<uint8_t>(hd), kRegRdx);
        } else {
            rc.load_byte_to(e, kRegRax, dst);
            if (hs >= 0) {
                e.alu_r8_r8(x86_op, kRegRax, static_cast<uint8_t>(hs));
            } else {
                rc.load_byte_to(e, kRegRdx, src);
                e.alu_r8_r8(x86_op, kRegRax, kRegRdx);
            }
            if (write_back) rc.store_byte_from(e, dst, kRegRax);
        }
    };

    auto emit_bin_ri = [&](uint8_t x86_ext, bool write_back) {
        uint8_t dst = dec_d_hi(inst);
        uint8_t k   = dec_k_imm(inst);
        int hd = rc.direct_r8(dst);
        if (hd >= 0) {
            e.alu_r8_imm8(x86_ext, static_cast<uint8_t>(hd), k);
        } else {
            rc.load_byte_to(e, kRegRax, dst);
            e.alu_r8_imm8(x86_ext, kRegRax, k);
            if (write_back) rc.store_byte_from(e, dst, kRegRax);
        }
    };

    switch (d.kind) {
        case AvrOpKind::Add:  emit_bin_rr(0x00u, false, true);  break;
        case AvrOpKind::Adc:  emit_bin_rr(0x10u, true,  true);  break;
        case AvrOpKind::Sub:  emit_bin_rr(0x28u, false, true);  break;
        case AvrOpKind::And:  emit_bin_rr(0x20u, false, true);  break;
        case AvrOpKind::Or:   emit_bin_rr(0x08u, false, true);  break;
        case AvrOpKind::Eor:  emit_bin_rr(0x30u, false, true);  break;
        case AvrOpKind::Cp:   emit_bin_rr(0x38u, false, false); break;

        case AvrOpKind::Subi: emit_bin_ri(5u, true);  break;
        case AvrOpKind::Andi: emit_bin_ri(4u, true);  break;
        case AvrOpKind::Ori:  emit_bin_ri(1u, true);  break;
        case AvrOpKind::Cpi:  emit_bin_ri(7u, false); break;

        case AvrOpKind::Adiw:
        case AvrOpKind::Sbiw: {
            uint8_t dst = dec_word_dst(inst);
            uint8_t k   = dec_word_k(inst);
            int hw = rc.find_word_slot(dst);
            if (hw >= 0) {
                if (d.kind == AvrOpKind::Adiw) e.add_r16_imm8(rc.slots[hw].host_reg, k);
                else                           e.sub_r16_imm8(rc.slots[hw].host_reg, k);
            } else {
                rc.load_u16_to_eax(e, dst);
                if (d.kind == AvrOpKind::Adiw) e.add_r16_imm8(kRegRax, k);
                else                           e.sub_r16_imm8(kRegRax, k);
                rc.store_u16_from_ax(e, dst);
            }
            break;
        }

        case AvrOpKind::Inc:
        case AvrOpKind::Dec:
        case AvrOpKind::Neg: {
            uint8_t dst = dec_d_addr(inst);
            int hd = rc.direct_r8(dst);
            uint8_t target = (hd >= 0) ? static_cast<uint8_t>(hd) : kRegRax;
            if (hd < 0) rc.load_byte_to(e, kRegRax, dst);
            if (d.kind == AvrOpKind::Inc)      e.inc_r8(target);
            else if (d.kind == AvrOpKind::Dec) e.dec_r8(target);
            else                               e.neg_r8(target);
            if (hd < 0) rc.store_byte_from(e, dst, kRegRax);
            break;
        }

        default:
            assert(false && "Unexpected op in emit_producer_op");
            break;
    }
}

#endif // ATMEGAVM_JIT_SUPPORTED

} // namespace

vjit::vjit(vcpu *cpu)
    : cpu_(cpu), cache_(kFlashWords), pending_patches_(kFlashWords) {
#if ATMEGAVM_JIT_SUPPORTED
    alloc_code_buffer();
    init_shared_stubs();
#endif
}

vjit::~vjit() {
#if ATMEGAVM_JIT_SUPPORTED
    free_code_buffer();
#endif
}

void vjit::alloc_code_buffer() {
#if ATMEGAVM_JIT_SUPPORTED
    // Allocate RW only (W^X): toggled to RX once stubs/blocks are finalized.
#ifdef _WIN32
    code_buf_ = static_cast<uint8_t *>(
        VirtualAlloc(nullptr, kCodeBufSize, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE));
#else
    void *p = mmap(nullptr, kCodeBufSize, PROT_READ | PROT_WRITE,
                   MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    code_buf_ = (p == MAP_FAILED) ? nullptr : static_cast<uint8_t *>(p);
#endif
    if (!code_buf_) {
        fprintf(stderr, "vjit: failed to allocate code buffer; falling back to interpreter.\n");
    }
    code_pos_ = 0;
    code_writable_ = (code_buf_ != nullptr);
#endif
}

void vjit::free_code_buffer() {
#if ATMEGAVM_JIT_SUPPORTED
    if (code_buf_) {
#ifdef _WIN32
        VirtualFree(code_buf_, 0, MEM_RELEASE);
#else
        munmap(code_buf_, kCodeBufSize);
#endif
        code_buf_ = nullptr;
    }
    shared_epilogue_ = nullptr;
    code_pos_ = 0;
    code_writable_ = false;
#endif
}

bool vjit::set_code_writable(bool writable) {
#if ATMEGAVM_JIT_SUPPORTED
    if (!code_buf_) {
        return false;
    }
    if (code_writable_ == writable) {
        return true;
    }
#ifdef _WIN32
    DWORD old_prot = 0;
    DWORD prot = writable ? PAGE_READWRITE : PAGE_EXECUTE_READ;
    if (!VirtualProtect(code_buf_, kCodeBufSize, prot, &old_prot)) {
        fprintf(stderr, "vjit: VirtualProtect failed; disabling JIT and falling back to interpreter.\n");
        return false;
    }
    if (!writable) {
        FlushInstructionCache(GetCurrentProcess(), code_buf_, kCodeBufSize);
    }
#else
    int prot = writable ? (PROT_READ | PROT_WRITE) : (PROT_READ | PROT_EXEC);
    if (mprotect(code_buf_, kCodeBufSize, prot) != 0) {
        fprintf(stderr, "vjit: mprotect failed; disabling JIT and falling back to interpreter.\n");
        return false;
    }
#endif
    code_writable_ = writable;
    return true;
#else
    (void) writable;
    return false;
#endif
}

void vjit::init_shared_stubs() {
#if ATMEGAVM_JIT_SUPPORTED
    if (!code_buf_) {
        shared_epilogue_ = nullptr;
        return;
    }
    if (!set_code_writable(true)) {
        free_code_buffer();
        return;
    }
    X64Emitter e(code_buf_, kCodeBufSize, code_pos_);
    shared_epilogue_ = e.cur();
    e.emit_epilogue();
    if (e.overflowed() || !set_code_writable(false)) {
        free_code_buffer();
    }
#endif
}

void vjit::invalidate() {
    for (auto &b : cache_) {
        b = CompiledBlock{};
    }
    for (auto &v : pending_patches_) {
        v.clear();
    }
    code_pos_ = 0;
    stats_ = JitStats{};
#if ATMEGAVM_JIT_SUPPORTED
    if (code_buf_) {
        init_shared_stubs();
    }
#endif
}

vjit::CompiledBlock vjit::compile_block(uint16_t start_pc) {
#if !ATMEGAVM_JIT_SUPPORTED
    (void) start_pc;
    return CompiledBlock{};
#else
    if (!code_buf_ || !shared_epilogue_) {
        return CompiledBlock{};
    }
    start_pc &= 0x3FFFu;
    if (cache_[start_pc].ext_entry != nullptr) {
        return cache_[start_pc];
    }

    if (code_pos_ + 32768u >= kCodeBufSize) {
        invalidate();
        if (!code_buf_ || !shared_epilogue_) {
            return CompiledBlock{};
        }
    }

    // 1. Decode a Basic Block starting at start_pc
    std::vector<DecodedAvr> insns;
    insns.reserve(kMaxBlockInsns);
    uint16_t cur_pc = start_pc;
    bool has_fallback = false;
    for (int i = 0; i < kMaxBlockInsns; ++i) {
        DecodedAvr d = decode_avr(cpu_, cur_pc);
        if (d.kind == AvrOpKind::Fallback || d.kind == AvrOpKind::FallbackControlFlow) {
            has_fallback = true;
        }
        insns.push_back(d);
        cur_pc = static_cast<uint16_t>((cur_pc + d.words) & 0x3FFFu);
        if (d.ends_block) {
            break;
        }
    }

    // 2. Backwards Dead-Flag-Elimination across the Basic Block
    std::vector<uint8_t> needed_flags(insns.size(), 0xFFu);
    uint8_t live = 0xFFu;
    for (int i = static_cast<int>(insns.size()) - 1; i >= 0; --i) {
        needed_flags[i] = live & insns[i].writes_flags;
        if (insns[i].writes_flags != 0u && needed_flags[i] == 0u) {
            stats_.dead_flags_elided++;
        }
        live = static_cast<uint8_t>((live & ~insns[i].writes_flags) | insns[i].reads_flags);
    }

    // 3. Detect ALU/CMP + BRcc macro-fusion & tight self-loop optimization
    const size_t n = insns.size();
    bool fuse_tail_branch = (n >= 2u) && can_fuse_alu_branch(insns[n - 2u], insns[n - 1u]);

    bool is_hot_self_loop = false;
    bool needs_sram_loop_guard = false;
    uint16_t branch_taken_pc = 0;
    uint16_t branch_fall_pc  = 0;

    if (n >= 1u && is_cond_branch(insns[n - 1u].kind)) {
        const DecodedAvr &br = insns[n - 1u];
        int8_t k = jit_sign_extend_7(br.inst >> 3u);
        branch_taken_pc = static_cast<uint16_t>((br.pc + k + 1) & 0x3FFFu);
        branch_fall_pc  = static_cast<uint16_t>((br.pc + 1u) & 0x3FFFu);

        // Tight self-loop: fused ALU+BRcc whose taken branch targets `start_pc`,
        // contains no Fallback calls, producer reads no flags, and the loop body
        // does not read any flag produced by insns[n-2] across the back-edge!
        if (fuse_tail_branch && !has_fallback && branch_taken_pc == start_pc &&
            insns[n - 2u].reads_flags == 0u) {
            uint8_t loop_live_strict = 0u;
            uint8_t loop_live_sram   = 0u;
            for (int i = static_cast<int>(n) - 1; i >= 0; --i) {
                uint8_t rf = insns[i].reads_flags;
                uint8_t rf_sram = (insns[i].kind == AvrOpKind::LddYZ) ? 0u : rf;
                loop_live_strict = static_cast<uint8_t>((loop_live_strict & ~insns[i].writes_flags) | rf);
                loop_live_sram   = static_cast<uint8_t>((loop_live_sram   & ~insns[i].writes_flags) | rf_sram);
            }
            if ((insns[n - 2u].writes_flags & loop_live_strict) == 0u) {
                is_hot_self_loop = true;
            } else if ((insns[n - 2u].writes_flags & loop_live_sram) == 0u) {
                // Only LddYZ could potentially read SREG (0x5F) across the back-edge.
                // Check if all Y/Z bases used by LddYZ/StdYZ are loop-invariant (no direct
                // writes to them and no Push/Pop aliasing), and emit a one-time SRAM entry guard!
                uint32_t written_mask = 0u;
                bool has_stack_op = false;
                uint32_t mem_base_mask = 0u;
                for (const auto &di : insns) {
                    uint16_t op = di.inst;
                    switch (di.kind) {
                        case AvrOpKind::Ldi:
                        case AvrOpKind::Subi:
                        case AvrOpKind::Sbci:
                        case AvrOpKind::Andi:
                        case AvrOpKind::Ori:
                            written_mask |= (1u << dec_d_hi(op));
                            break;
                        case AvrOpKind::Mov:
                        case AvrOpKind::Add:
                        case AvrOpKind::Adc:
                        case AvrOpKind::Sub:
                        case AvrOpKind::Sbc:
                        case AvrOpKind::And:
                        case AvrOpKind::Or:
                        case AvrOpKind::Eor:
                        case AvrOpKind::Inc:
                        case AvrOpKind::Dec:
                        case AvrOpKind::Com:
                        case AvrOpKind::Neg:
                        case AvrOpKind::Lsr:
                        case AvrOpKind::Asr:
                        case AvrOpKind::Ror:
                            written_mask |= (1u << dec_d_addr(op));
                            break;
                        case AvrOpKind::Movw: {
                            uint8_t d0 = static_cast<uint8_t>(((op >> 4u) & 0x0Fu) << 1u);
                            written_mask |= (3u << d0);
                            break;
                        }
                        case AvrOpKind::Adiw:
                        case AvrOpKind::Sbiw:
                            written_mask |= (3u << dec_word_dst(op));
                            break;
                        case AvrOpKind::LddYZ:
                            written_mask |= (1u << dec_d_addr(op));
                            mem_base_mask |= (3u << dec_yz_reg(op));
                            break;
                        case AvrOpKind::StdYZ:
                            mem_base_mask |= (3u << dec_yz_reg(op));
                            break;
                        case AvrOpKind::Push:
                        case AvrOpKind::Pop:
                            has_stack_op = true;
                            break;
                        default:
                            break;
                    }
                }
                if (!has_stack_op && (written_mask & mem_base_mask) == 0u) {
                    is_hot_self_loop = true;
                    needs_sram_loop_guard = true;
                }
            }
        }
    }

    // 4. Build Host Register Cache allocation for this Basic Block
    const RegCache rc = RegCache::build(insns, is_hot_self_loop);
    stats_.cached_regs_allocated += rc.count;
    if (is_hot_self_loop) {
        stats_.self_loops_optimized++;
    }

    // 5. Emit x86-64 machine code (W^X: temporarily toggle code buffer to RW)
    if (!set_code_writable(true)) {
        free_code_buffer();
        invalidate();
        return CompiledBlock{};
    }
    X64Emitter e(code_buf_, kCodeBufSize, code_pos_);
    CompiledBlock blk{};
    blk.ext_entry = e.cur();
    e.emit_prologue();
    blk.body_entry = e.cur();

    // Register block so intra-block/self-chained jumps resolve to body_entry;
    // incoming pending_patches_ are applied only after verifying !e.overflowed().
    cache_[start_pc] = blk;

    const uint32_t sram_start = cpu_->sram_start();
    const uint32_t sram_size = (cpu_->data_space_size() > sram_start)
                                   ? static_cast<uint32_t>(cpu_->data_space_size() - sram_start)
                                   : static_cast<uint32_t>(SRAM_SIZE);

    uint32_t native_cycles_fall = 0;
    for (const auto &di : insns) {
        switch (di.kind) {
            case AvrOpKind::Fallback:
            case AvrOpKind::FallbackControlFlow:
                break; // Accounted directly by vcpu::step_from_pc
            case AvrOpKind::Adiw:
            case AvrOpKind::Sbiw:
            case AvrOpKind::LddYZ:
            case AvrOpKind::StdYZ:
            case AvrOpKind::Push:
            case AvrOpKind::Pop:
            case AvrOpKind::Rjmp:
                native_cycles_fall += 2u;
                break;
            case AvrOpKind::Jmp:
                native_cycles_fall += 3u;
                break;
            default:
                native_cycles_fall += 1u;
                break;
        }
    }
    const uint32_t native_cycles_taken = native_cycles_fall + 1u;

    // Preload cached AVR registers into host GPRs (and load loop budget into R10D/R11D for self-loops)
    rc.emit_preload(e);
    std::vector<uint8_t *> sram_guard_bails;
    if (is_hot_self_loop && needs_sram_loop_guard) {
        // Verify ONCE before entering the tight loop that every loop-invariant LDD/STD
        // lands inside internal SRAM (never aliasing registers, SREG, or extended I/O!).
        for (const auto &di : insns) {
            if (di.kind == AvrOpKind::LddYZ || di.kind == AvrOpKind::StdYZ) {
                rc.load_u16_to_eax(e, dec_yz_reg(di.inst));
                uint8_t q = dec_yz_q(di.inst);
                if (q != 0u) e.add_r16_imm8(kRegRax, q);
                e.cmp_eax_sram_bounds(sram_start, sram_size);
                sram_guard_bails.push_back(e.jae_rel32());
            }
        }
    }
    if (is_hot_self_loop) {
        e.load_loop_budget();
    }
    uint8_t *inner_loop_entry = e.cur();

    const uint8_t block_steps = static_cast<uint8_t>(n);
    bool emitted_exit = false;

    // Helper: emit static block transition (flushing cached regs first)
    auto emit_transition = [&](uint16_t target_pc, bool already_committed_budget, uint32_t add_cycles) {
        target_pc &= 0x3FFFu;
        rc.emit_flush(e);
        if (!already_committed_budget) {
            e.add_ctx_steps_imm8(block_steps);
            e.add_ctx_cycles_imm32(add_cycles);
            e.sub_ctx_budget_imm8(block_steps);
        }
        uint8_t *budget_out = already_committed_budget ? nullptr : e.jle_rel32();

        if (cache_[target_pc].body_entry != nullptr) {
            e.jmp_rel32(cache_[target_pc].body_entry);
        } else {
            uint8_t *patch = e.jmp_rel32();
            if (!e.overflowed()) {
                pending_patches_[target_pc].push_back(PatchSite{patch});
            }
            e.patch_local_rel32(patch, e.cur());
        }

        if (budget_out != nullptr) {
            e.patch_local_rel32(budget_out, e.cur());
        }
        e.mov_ctx_pc_imm32(target_pc);
        e.jmp_rel32(shared_epilogue_);
    };

    // Helper: emit slow-path C call with register cache coherence & loop budget preservation
    auto emit_slow_load_wrapper = [&]() {
        rc.emit_flush(e);
        if (is_hot_self_loop) e.spill_loop_budget();
        e.emit_call_slow_load();
        if (is_hot_self_loop) e.restore_loop_budget();
        rc.emit_preload(e);
    };

    auto emit_slow_store_wrapper = [&]() {
        rc.emit_flush(e);
        if (is_hot_self_loop) e.spill_loop_budget();
        e.emit_call_slow_store();
        if (is_hot_self_loop) e.restore_loop_budget();
        rc.emit_preload(e);
    };

    bool carry_in_cf = false;

    for (size_t idx = 0; idx < n; ++idx) {
        // Handle fused (ALU/CMP + BRcc) pair at the tail of the block!
        if (fuse_tail_branch && idx == n - 2u) {
            const DecodedAvr &prod = insns[n - 2u];
            const DecodedAvr &br   = insns[n - 1u];
            const uint8_t jcc_op   = x86_jcc_for_branch(br);

            stats_.native_insns_compiled += 2;
            stats_.fused_branches++;

            if (is_hot_self_loop) {
                // === ULTRA-FAST SELF-LOOP LATCH ===
                // Budget check BEFORE the fused producer so EFLAGS flow straight into `jcc inner_loop_entry`!
                e.sub_loop_budget_imm8(block_steps);
                uint8_t *to_cold_iter = e.jle_rel32();

                // Hot iteration: producer -> direct jcc back to inner_loop_entry (ZERO SREG write!)
                emit_producer_op(e, rc, prod, false);
                e.jcc_rel32(jcc_op, inner_loop_entry);

                // Hot fall-through (branch not taken, budget > 0): materialize exact SREG, commit & chain!
                emit_save_flags_for_producer(e, prod);
                e.commit_loop_budget(block_steps, native_cycles_taken, 1u);
                emit_transition(branch_fall_pc, /*already_committed_budget=*/true, 0u);

                // Cold final iteration (budget <= 0 after this iter): materialize SREG & return to C++
                e.patch_local_rel32(to_cold_iter, e.cur());
                emit_producer_op(e, rc, prod, false);
                uint8_t *to_cold_taken = e.jcc_rel32(jcc_op);

                // Cold fall-through exit
                emit_save_flags_for_producer(e, prod);
                rc.emit_flush(e);
                e.commit_loop_budget(block_steps, native_cycles_taken, 1u);
                e.mov_ctx_pc_imm32(branch_fall_pc);
                e.jmp_rel32(shared_epilogue_);

                // Cold taken exit
                e.patch_local_rel32(to_cold_taken, e.cur());
                emit_save_flags_for_producer(e, prod);
                rc.emit_flush(e);
                e.commit_loop_budget(block_steps, native_cycles_taken, 0u);
                e.mov_ctx_pc_imm32(branch_taken_pc);
                e.jmp_rel32(shared_epilogue_);
            } else {
                // Non-self-loop fused ALU/CMP + BRcc: branch directly on x86 EFLAGS (no SREG load stall!)
                emit_producer_op(e, rc, prod, carry_in_cf);
                carry_in_cf = false;
                uint8_t *to_taken = e.jcc_rel32(jcc_op);

                // Fall-through path (EFLAGS still live from prod!)
                emit_save_flags_for_producer(e, prod);
                emit_transition(branch_fall_pc, false, native_cycles_fall);

                // Taken path (EFLAGS still live from prod!)
                e.patch_local_rel32(to_taken, e.cur());
                emit_save_flags_for_producer(e, prod);
                emit_transition(branch_taken_pc, false, native_cycles_taken);
            }

            emitted_exit = true;
            break;
        }

        const DecodedAvr &d = insns[idx];
        const uint16_t inst = d.inst;
        const bool need_flags = (needed_flags[idx] != 0u);

        // Check if this instruction can pass x86 CF directly to insns[idx+1] (Adc / Ror)
        // Guard: do not pass CF into the tail fused producer of a hot self-loop (budget check sits before it)
        bool pass_cf_next = false;
        if (idx + 1u < n && !(is_hot_self_loop && idx + 1u == n - 2u)) {
            if (can_pass_cf(d, insns[idx + 1u], needed_flags[idx])) {
                pass_cf_next = true;
            }
        }

        auto emit_arith_or_logic_save = [&](bool is_logic, bool with_h, bool with_c, bool sticky_z) {
            if (pass_cf_next) {
                carry_in_cf = true;
                stats_.dead_flags_elided++;
            } else if (need_flags) {
                if (is_logic) e.emit_save_logic_flags(with_c);
                else          e.emit_save_arith_flags(with_h, with_c, sticky_z);
            }
        };

        switch (d.kind) {
            case AvrOpKind::Nop:
                stats_.native_insns_compiled++;
                break;

            case AvrOpKind::Ldi:
                rc.store_byte_imm(e, dec_d_hi(inst), dec_k_imm(inst));
                stats_.native_insns_compiled++;
                break;

            case AvrOpKind::Mov: {
                uint8_t dst = dec_d_addr(inst);
                uint8_t src = dec_r_addr(inst);
                int hd = rc.direct_r8(dst);
                int hs = rc.direct_r8(src);
                if (hd >= 0 && hs >= 0) {
                    e.mov_r8_r8(static_cast<uint8_t>(hd), static_cast<uint8_t>(hs));
                } else {
                    rc.load_byte_to(e, kRegRax, src);
                    rc.store_byte_from(e, dst, kRegRax);
                }
                stats_.native_insns_compiled++;
                break;
            }

            case AvrOpKind::Movw: {
                uint8_t src = static_cast<uint8_t>((inst & 0x0Fu) << 1u);
                uint8_t dst = static_cast<uint8_t>(((inst >> 4u) & 0x0Fu) << 1u);
                int hws = rc.find_word_slot(src);
                int hwd = rc.find_word_slot(dst);
                if (hws >= 0 && hwd >= 0) {
                    e.mov_r16_r16(rc.slots[hwd].host_reg, rc.slots[hws].host_reg);
                } else {
                    rc.load_u16_to_eax(e, src);
                    rc.store_u16_from_ax(e, dst);
                }
                stats_.native_insns_compiled++;
                break;
            }

            case AvrOpKind::Add:
                emit_producer_op(e, rc, d, false);
                emit_arith_or_logic_save(false, true, true, false);
                stats_.native_insns_compiled++;
                break;

            case AvrOpKind::Adc:
                emit_producer_op(e, rc, d, carry_in_cf);
                carry_in_cf = false;
                emit_arith_or_logic_save(false, true, true, false);
                stats_.native_insns_compiled++;
                break;

            case AvrOpKind::Sub:
            case AvrOpKind::Subi:
                emit_producer_op(e, rc, d, false);
                emit_arith_or_logic_save(false, true, true, false);
                stats_.native_insns_compiled++;
                break;

            case AvrOpKind::Sbc: {
                uint8_t dst = dec_d_addr(inst);
                uint8_t src = dec_r_addr(inst);
                int hd = rc.direct_r8(dst);
                int hs = rc.direct_r8(src);
                e.load_avr_carry_to_cf();
                if (hd >= 0 && hs >= 0) {
                    e.alu_r8_r8(0x18u, static_cast<uint8_t>(hd), static_cast<uint8_t>(hs));
                } else if (hd >= 0) {
                    rc.load_byte_to(e, kRegRdx, src);
                    e.alu_r8_r8(0x18u, static_cast<uint8_t>(hd), kRegRdx);
                } else {
                    rc.load_byte_to(e, kRegRax, dst);
                    rc.load_byte_to(e, kRegRdx, src);
                    e.alu_r8_r8(0x18u, kRegRax, kRegRdx);
                    rc.store_byte_from(e, dst, kRegRax);
                }
                if (need_flags) e.emit_save_arith_flags(true, true, true);
                stats_.native_insns_compiled++;
                break;
            }

            case AvrOpKind::Sbci: {
                uint8_t dst = dec_d_hi(inst);
                uint8_t k   = dec_k_imm(inst);
                int hd = rc.direct_r8(dst);
                e.load_avr_carry_to_cf();
                if (hd >= 0) {
                    e.alu_r8_imm8(3u, static_cast<uint8_t>(hd), k);
                } else {
                    rc.load_byte_to(e, kRegRax, dst);
                    e.alu_r8_imm8(3u, kRegRax, k);
                    rc.store_byte_from(e, dst, kRegRax);
                }
                if (need_flags) e.emit_save_arith_flags(true, true, true);
                stats_.native_insns_compiled++;
                break;
            }

            case AvrOpKind::Adiw:
            case AvrOpKind::Sbiw:
                emit_producer_op(e, rc, d, false);
                emit_arith_or_logic_save(false, false, true, false);
                stats_.native_insns_compiled++;
                break;

            case AvrOpKind::Inc:
            case AvrOpKind::Dec:
                emit_producer_op(e, rc, d, false);
                if (need_flags) e.emit_save_arith_flags(false, false, false);
                stats_.native_insns_compiled++;
                break;

            case AvrOpKind::And:
            case AvrOpKind::Andi:
            case AvrOpKind::Or:
            case AvrOpKind::Ori:
            case AvrOpKind::Eor:
                emit_producer_op(e, rc, d, false);
                if (need_flags) e.emit_save_logic_flags(false);
                stats_.native_insns_compiled++;
                break;

            case AvrOpKind::Cp:
            case AvrOpKind::Cpi:
                if (need_flags) {
                    emit_producer_op(e, rc, d, false);
                    e.emit_save_arith_flags(true, true, false);
                }
                stats_.native_insns_compiled++;
                break;

            case AvrOpKind::Cpc:
                if (need_flags) {
                    rc.load_byte_to(e, kRegRax, dec_d_addr(inst));
                    e.load_avr_carry_to_cf();
                    rc.load_byte_to(e, kRegRdx, dec_r_addr(inst));
                    e.alu_r8_r8(0x18u, kRegRax, kRegRdx); // sbb al, dl
                    e.emit_save_arith_flags(true, true, true);
                }
                stats_.native_insns_compiled++;
                break;

            case AvrOpKind::Com: {
                uint8_t dst = dec_d_addr(inst);
                int hd = rc.direct_r8(dst);
                uint8_t target = (hd >= 0) ? static_cast<uint8_t>(hd) : kRegRax;
                if (hd < 0) rc.load_byte_to(e, kRegRax, dst);
                e.not_r8(target);
                if (hd < 0) rc.store_byte_from(e, dst, kRegRax);
                if (need_flags) {
                    e.test_r8_r8(target);
                    e.emit_save_logic_flags(true);
                }
                stats_.native_insns_compiled++;
                break;
            }

            case AvrOpKind::Neg:
                emit_producer_op(e, rc, d, false);
                emit_arith_or_logic_save(false, true, true, false);
                stats_.native_insns_compiled++;
                break;

            case AvrOpKind::Lsr:
            case AvrOpKind::Asr:
            case AvrOpKind::Ror: {
                uint8_t dst = dec_d_addr(inst);
                int hd = rc.direct_r8(dst);
                uint8_t target = (hd >= 0) ? static_cast<uint8_t>(hd) : kRegRax;
                if (d.kind == AvrOpKind::Ror) {
                    if (!carry_in_cf) e.load_avr_carry_to_cf();
                    carry_in_cf = false;
                }
                if (hd < 0) rc.load_byte_to(e, kRegRax, dst);
                if (d.kind == AvrOpKind::Lsr)      e.shr_r8_1(target);
                else if (d.kind == AvrOpKind::Asr) e.sar_r8_1(target);
                else                               e.rcr_r8_1(target);
                if (hd < 0) rc.store_byte_from(e, dst, kRegRax);
                if (need_flags) {
                    e.u8(0x0F); e.u8(0x92); e.u8(0xC1); // setc cl
                    e.test_r8_r8(target);
                    e.emit_save_shift_flags();
                }
                stats_.native_insns_compiled++;
                break;
            }

            case AvrOpKind::LddYZ: {
                uint8_t dst = dec_d_addr(inst);
                uint8_t idx_reg = dec_yz_reg(inst);
                uint8_t q = dec_yz_q(inst);
                rc.load_u16_to_eax(e, idx_reg);
                if (q != 0u) e.add_r16_imm8(kRegRax, q);
                int hd = rc.direct_r8(dst);
                if (is_hot_self_loop && needs_sram_loop_guard) {
                    // Entry guard already proved this loop-invariant address is in SRAM [0x60..0x85F]
                    if (hd >= 0) {
                        e.mov_r8_ram_rax(static_cast<uint8_t>(hd));
                    } else {
                        e.mov_r8_ram_rax(kRegRax);
                        rc.store_byte_from(e, dst, kRegRax);
                    }
                } else {
                    e.cmp_eax_sram_bounds(sram_start, sram_size);
                    uint8_t *slow = e.jae_rel32();
                    if (hd >= 0) {
                        e.mov_r8_ram_rax(static_cast<uint8_t>(hd));
                    } else {
                        e.mov_r8_ram_rax(kRegRax);
                        rc.store_byte_from(e, dst, kRegRax);
                    }
                    uint8_t *done = e.jmp_rel32();
                    e.patch_local_rel32(slow, e.cur());
                    emit_slow_load_wrapper();
                    rc.store_byte_from(e, dst, kRegRax);
                    e.patch_local_rel32(done, e.cur());
                }
                stats_.native_insns_compiled++;
                break;
            }

            case AvrOpKind::StdYZ: {
                uint8_t src = dec_d_addr(inst);
                uint8_t idx_reg = dec_yz_reg(inst);
                uint8_t q = dec_yz_q(inst);
                rc.load_u16_to_eax(e, idx_reg);
                if (q != 0u) e.add_r16_imm8(kRegRax, q);
                int hs = rc.direct_r8(src);
                if (is_hot_self_loop && needs_sram_loop_guard) {
                    // Entry guard already proved this loop-invariant address is in SRAM [0x60..0x85F]
                    if (hs >= 0) {
                        e.mov_ram_rax_r8(static_cast<uint8_t>(hs));
                    } else {
                        rc.load_byte_to(e, kRegRdx, src);
                        e.mov_ram_rax_r8(kRegRdx);
                    }
                } else {
                    e.cmp_eax_sram_bounds(sram_start, sram_size);
                    uint8_t *slow = e.jae_rel32();
                    if (hs >= 0) {
                        e.mov_ram_rax_r8(static_cast<uint8_t>(hs));
                    } else {
                        rc.load_byte_to(e, kRegRdx, src);
                        e.mov_ram_rax_r8(kRegRdx);
                    }
                    uint8_t *done = e.jmp_rel32();
                    e.patch_local_rel32(slow, e.cur());
                    rc.load_byte_to(e, kRegRdx, src);
                    emit_slow_store_wrapper();
                    e.patch_local_rel32(done, e.cur());
                }
                stats_.native_insns_compiled++;
                break;
            }

            case AvrOpKind::Push: {
                uint8_t src = dec_d_addr(inst);
                e.movzx_r32_ram16(kRegRax, 0x5Du);
                e.cmp_eax_sram_bounds(sram_start, sram_size);
                uint8_t *slow = e.jae_rel32();
                int hs = rc.direct_r8(src);
                if (hs >= 0) {
                    e.mov_ram_rax_r8(static_cast<uint8_t>(hs));
                } else {
                    rc.load_byte_to(e, kRegRdx, src);
                    e.mov_ram_rax_r8(kRegRdx);
                }
                uint8_t *done = e.jmp_rel32();
                e.patch_local_rel32(slow, e.cur());
                // Preserve original SP across slow store (handles SP == 0x5D / 0x5E aliasing!)
                e.spill_eax_slot();
                rc.load_byte_to(e, kRegRdx, src);
                emit_slow_store_wrapper();
                e.restore_eax_slot();
                e.patch_local_rel32(done, e.cur());
                e.sub_r16_imm8(kRegRax, 1u);
                e.mov_ram16_r16(0x5Du, kRegRax);
                stats_.native_insns_compiled++;
                break;
            }

            case AvrOpKind::Pop: {
                uint8_t dst = dec_d_addr(inst);
                e.movzx_r32_ram16(kRegRax, 0x5Du);
                e.add_r16_imm8(kRegRax, 1u);
                e.mov_ram16_r16(0x5Du, kRegRax);
                e.cmp_eax_sram_bounds(sram_start, sram_size);
                uint8_t *slow = e.jae_rel32();
                int hd = rc.direct_r8(dst);
                if (hd >= 0) {
                    e.mov_r8_ram_rax(static_cast<uint8_t>(hd));
                } else {
                    e.mov_r8_ram_rax(kRegRax);
                    rc.store_byte_from(e, dst, kRegRax);
                }
                uint8_t *done = e.jmp_rel32();
                e.patch_local_rel32(slow, e.cur());
                emit_slow_load_wrapper();
                rc.store_byte_from(e, dst, kRegRax);
                e.patch_local_rel32(done, e.cur());
                stats_.native_insns_compiled++;
                break;
            }

            case AvrOpKind::Rjmp: {
                int16_t k = jit_sign_extend_12(inst);
                uint16_t target = static_cast<uint16_t>((d.pc + k + 1) & 0x3FFFu);
                stats_.native_insns_compiled++;
                emit_transition(target, false, native_cycles_fall);
                emitted_exit = true;
                break;
            }

            case AvrOpKind::Jmp: {
                uint16_t target = d.word2 & 0x3FFFu;
                stats_.native_insns_compiled++;
                emit_transition(target, false, native_cycles_fall);
                emitted_exit = true;
                break;
            }

            case AvrOpKind::Breq:
            case AvrOpKind::Brne:
            case AvrOpKind::BrcsBrcc:
            case AvrOpKind::Brpl:
            case AvrOpKind::Brlt:
            case AvrOpKind::Brge:
            case AvrOpKind::BrbsBrbc: {
                uint8_t flag_mask = 0;
                bool branch_if_set = false;
                switch (d.kind) {
                    case AvrOpKind::Breq:     flag_mask = kFlagZ; branch_if_set = true;  break;
                    case AvrOpKind::Brne:     flag_mask = kFlagZ; branch_if_set = false; break;
                    case AvrOpKind::BrcsBrcc: flag_mask = kFlagC; branch_if_set = ((inst & 0x400u) == 0u); break;
                    case AvrOpKind::Brpl:     flag_mask = kFlagN; branch_if_set = false; break;
                    case AvrOpKind::Brlt:     flag_mask = kFlagS; branch_if_set = true;  break;
                    case AvrOpKind::Brge:     flag_mask = kFlagS; branch_if_set = false; break;
                    case AvrOpKind::BrbsBrbc:
                        flag_mask = static_cast<uint8_t>(1u << (inst & 7u));
                        branch_if_set = ((inst & 0x400u) == 0u);
                        break;
                    default: break;
                }

                stats_.native_insns_compiled++;
                e.test_ram_imm8(0x5Fu, flag_mask);
                uint8_t *to_taken = branch_if_set ? e.jnz_rel32() : e.jz_rel32();
                emit_transition(branch_fall_pc, false, native_cycles_fall);
                e.patch_local_rel32(to_taken, e.cur());
                emit_transition(branch_taken_pc, false, native_cycles_taken);
                emitted_exit = true;
                break;
            }

            case AvrOpKind::Fallback:
                rc.emit_flush(e);
                e.emit_call_fallback_step(d.pc);
                rc.emit_preload(e);
                stats_.fallback_insns_compiled++;
                break;

            case AvrOpKind::FallbackControlFlow:
                rc.emit_flush(e);
                e.emit_call_fallback_step(d.pc);
                e.mov_ctx_pc_eax();
                e.add_ctx_steps_imm8(block_steps);
                e.add_ctx_cycles_imm32(native_cycles_fall);
                e.sub_ctx_budget_imm8(block_steps);
                e.jmp_rel32(shared_epilogue_);
                stats_.fallback_insns_compiled++;
                emitted_exit = true;
                break;
        }
    }

    if (!emitted_exit) {
        emit_transition(cur_pc, false, native_cycles_fall);
    }

    if (!sram_guard_bails.empty()) {
        uint8_t *bail_target = e.cur();
        for (uint8_t *site : sram_guard_bails) {
            e.patch_local_rel32(site, bail_target);
        }
        // Speculative SRAM guard failed (e.g., Y/Z aliases SREG 0x5F or R28..R31):
        // Execute 1 step in the exact interpreter (advancing to start_pc+1) and return.
        e.emit_call_fallback_step(start_pc);
        e.mov_ctx_pc_eax();
        e.add_ctx_steps_imm8(1u);
        e.sub_ctx_budget_imm8(1u);
        e.jmp_rel32(shared_epilogue_);
    }

    if (e.overflowed()) {
        invalidate();
        return CompiledBlock{};
    }

    for (const PatchSite &site : pending_patches_[start_pc]) {
        e.patch_local_rel32(site.disp32_ptr, blk.body_entry);
        stats_.patched_jumps++;
    }
    pending_patches_[start_pc].clear();

    if (!set_code_writable(false)) {
        free_code_buffer();
        invalidate();
        return CompiledBlock{};
    }

    stats_.compiled_blocks++;
    stats_.code_bytes_used = code_pos_;
    return blk;
#endif
}

uint64_t vjit::run(int32_t budget) {
    if (budget <= 0) {
        return 0;
    }
#if !ATMEGAVM_JIT_SUPPORTED
    for (int32_t i = 0; i < budget; ++i) {
        cpu_->step();
    }
    return static_cast<uint64_t>(budget);
#else
    if (!code_buf_ || !shared_epilogue_) {
        for (int32_t i = 0; i < budget; ++i) {
            cpu_->step();
        }
        return static_cast<uint64_t>(budget);
    }
    JitContext ctx{};
    ctx.ram = cpu_->ram_base();
    ctx.cpu = cpu_;
    ctx.pc = cpu_->get_pc();
    ctx.budget = budget;
    ctx.steps_run = 0;
    ctx.cycles_run = 0;
    struct BudgetGuard {
        vcpu *cpu;
        ~BudgetGuard() { cpu->set_active_jit_budget(nullptr); }
    } budget_guard{cpu_};
    (void) budget_guard;
    cpu_->set_active_jit_budget(&ctx.budget);

    while (ctx.budget > 0) {
        uint16_t pc = static_cast<uint16_t>(ctx.pc & 0x3FFFu);
        CompiledBlock blk = cache_[pc];
        if (blk.ext_entry == nullptr) {
            blk = compile_block(pc);
        }
        if (blk.ext_entry == nullptr) {
            ctx.pc = cpu_->step_from_pc(pc);
            ctx.steps_run++;
            ctx.budget--;
        } else {
            auto fn = reinterpret_cast<JitBlockFn>(blk.ext_entry);
            fn(&ctx);
            if (ctx.cycles_run > 0u) {
                cpu_->add_cycles(ctx.cycles_run);
                ctx.cycles_run = 0;
            }
        }
        if (cpu_->is_sleeping() || cpu_->consume_jit_break()) {
            break;
        }
    }

    cpu_->set_pc(static_cast<uint16_t>(ctx.pc & 0x3FFFu));
    return ctx.steps_run;
#endif
}
