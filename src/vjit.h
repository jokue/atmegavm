#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

class vcpu;

#if defined(__x86_64__) || defined(_M_X64)
#define ATMEGAVM_JIT_SUPPORTED 1
#else
#define ATMEGAVM_JIT_SUPPORTED 0
#endif

struct JitStats {
    uint64_t compiled_blocks = 0;
    uint64_t code_bytes_used = 0;
    uint64_t native_insns_compiled = 0;
    uint64_t fallback_insns_compiled = 0;
    uint64_t dead_flags_elided = 0;
    uint64_t patched_jumps = 0;
    uint64_t fused_branches = 0;
    uint64_t cached_regs_allocated = 0;
    uint64_t self_loops_optimized = 0;
};

struct JitContext {
    uint8_t *ram;          // +0x00: vsram::ram[0] (R0..R31, I/O incl. SP/SREG, SRAM)
    vcpu    *cpu;          // +0x08: vcpu* for C-fallback helpers
    uint32_t pc;           // +0x10: current AVR word PC (0..0x3FFF)
    int32_t  budget;       // +0x14: step budget before returning to C++
    uint64_t steps_run;    // +0x18: cumulative executed AVR instructions
    uint64_t cycles_run;   // +0x20: cumulative native AVR clock cycles (excl. C-fallbacks)
};

static_assert(offsetof(JitContext, ram)        == 0x00, "JitContext::ram offset mismatch");
static_assert(offsetof(JitContext, cpu)        == 0x08, "JitContext::cpu offset mismatch");
static_assert(offsetof(JitContext, pc)         == 0x10, "JitContext::pc offset mismatch");
static_assert(offsetof(JitContext, budget)     == 0x14, "JitContext::budget offset mismatch");
static_assert(offsetof(JitContext, steps_run)  == 0x18, "JitContext::steps_run offset mismatch");
static_assert(offsetof(JitContext, cycles_run) == 0x20, "JitContext::cycles_run offset mismatch");

class vjit {
public:
    static constexpr size_t kFlashWords = 16u * 1024u;
    static constexpr size_t kCodeBufSize = 4u * 1024u * 1024u; // 4 MiB executable code cache
    static constexpr int    kMaxBlockInsns = 64;

    explicit vjit(vcpu *cpu);
    ~vjit();

    vjit(const vjit &) = delete;
    vjit &operator=(const vjit &) = delete;

    static bool is_supported() { return ATMEGAVM_JIT_SUPPORTED != 0; }

    // Execute up to `budget` AVR instructions starting from cpu->get_pc().
    // Returns the exact number of AVR instructions executed.
    uint64_t run(int32_t budget);

    // Clear all compiled blocks (e.g., after re-flashing Flash memory).
    void invalidate();

    const JitStats &stats() const { return stats_; }

private:
    using JitBlockFn = void (*)(JitContext *);

    struct CompiledBlock {
        uint8_t *ext_entry = nullptr;  // External entry called from C++ (with prologue)
        uint8_t *body_entry = nullptr; // Internal entry targeted by chained jmp rel32
    };

    struct PatchSite {
        uint8_t *disp32_ptr = nullptr; // Pointer to rel32 field of jmp rel32
    };

    vcpu *cpu_ = nullptr;
    uint8_t *code_buf_ = nullptr;
    size_t code_pos_ = 0;
    uint8_t *shared_epilogue_ = nullptr;
    bool code_writable_ = false;

    std::vector<CompiledBlock> cache_;
    std::vector<std::vector<PatchSite>> pending_patches_;
    JitStats stats_{};

    void alloc_code_buffer();
    void free_code_buffer();
    bool set_code_writable(bool writable);
    void init_shared_stubs();
    CompiledBlock compile_block(uint16_t start_pc);
};
