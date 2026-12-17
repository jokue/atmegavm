#pragma once

#include <cstdint>
#include <array>
#include <functional>

#define BYTE_TO_BINARY(byte)  \
  (((byte) & 0x80) ? '1' : '0'), \
  (((byte) & 0x40) ? '1' : '0'), \
  (((byte) & 0x20) ? '1' : '0'), \
  (((byte) & 0x10) ? '1' : '0'), \
  (((byte) & 0x08) ? '1' : '0'), \
  (((byte) & 0x04) ? '1' : '0'), \
  (((byte) & 0x02) ? '1' : '0'), \
  (((byte) & 0x01) ? '1' : '0')

#ifdef ATMEGAVM_TRACE
#define DEBUG_PRINTF(...) do{ fprintf(stderr, __VA_ARGS__ ); } while( false )
#define DEBUG_PRINT(...) do{ fprintf(stdout, __VA_ARGS__ ); } while( false )
#else
#define DEBUG_PRINTF(...) do{ } while (false)
#define DEBUG_PRINT(...) do{ } while (false)
#endif

#define GPREG_SIZE 32u //General Purpose Register Size

#define PAGE_SIZE 128
#define PAGE_OFFSET 8u
#define MEM_CACHE_SIZE (1u << (16u - PAGE_OFFSET))
#define IO_CACHE_SIZE 224

//Register Summary:
#define UDR 0x0C

#define ZH R31
#define ZL R30
#define YH R29
#define YL R28
#define XH R27
#define XL R26

#define SPL 0x3D //61
#define SPH 0x3E //62

#define SREG 0x3F

#define SREG_I_I 7u
#define SREG_T_I 6u
#define SREG_H_I 5u
#define SREG_S_I 4u
#define SREG_V_I 3u
#define SREG_N_I 2u
#define SREG_Z_I 1u
#define SREG_C_I 0u

#define ALU_ADD 0
#define ALU_ADC 1
#define ALU_SUB 2

#define ALU_MUL 3
#define ALU_INC 4
#define ALU_DEC 5
#define ALU_ASR 9

#define ALU_AND 6
#define ALU_OR 14
#define ALU_ORI ALU_OR
#define ALU_EOR 10

#define ALU_CP 7
#define ALU_CPC 8
#define ALU_CPI ALU_CP

#define ALU_LSL 11
#define ALU_LSR 12
#define ALU_NEG 13

#define ALU_ROL 15
#define ALU_ROR 16

#define ALU_SBC 17
#define ALU_SBCI 18

#define ALU_SUBW 19
#define ALU_ADDW 20
#define ALU_COM 21

#define ALU_CMDS 22

#define SET_BIT(A, i, val) \
        do { (A) &= static_cast<uint8_t>(~(1u << (i))); (A) |= static_cast<uint8_t>(((val) & 1u) << (i)); } while (false)

#define GET_BIT(dest, i, src) \
        do { (dest) = (((src) >> (i)) & 0x01u); } while (false)

#define OFFSET_TO_SRAM 0x4000u
#define OFFSET_TO_IOREG 0x20u

//OPCODES
#define RET_OPC 0x9508u
#define RETI_OPC 0x9518u
#define IJMP_OPC 0x9409u
#define ICALL_OPC 0x9509u
#define SLEEP_OPC 0x9588u
#define WDR_OPC 0x95A8u

#define BSET_BCLR_MASK 0xFF0Fu
#define BSET_BCLR_OPC 0x9408u

#define SWAP_MASK 0xFE0Fu
#define SWAP_OPC 0x9402u

#define BST_BLD_MASK 0xFC08u
#define BST_BLD_OPC 0xF800u

#define MULS_MASK 0xFF00u
#define MULS_OPC 0x0200u

#define BRBS_BRBC_MASK 0xF800u
#define BRBS_BRBC_OPC 0xF000u

#define RJMP_OPC 0xC000u
#define RJMP_MASK 0xF000u

#define EOR_MASK 0xFC00u
#define EOR_OPC 0x2400u

#define LDI_MASK 0xF000u
#define LDI_OPC 0xE000u

#define ORI_MASK 0xF000u
#define ORI_OPC 0x6000u

#define CPI_MASK 0xF000u
#define CPI_OPC 0x3000u

#define LPM_MASK 0xFE0Fu
#define LPM_1_OPC 0x95C8u
#define LPM_2_OPC 0x9004u
#define LPM_3_OPC 0x9005u

#define POP_PUSH_MASK 0xFC0Fu
#define POP_PUSH_OPC 0x900Fu

#define ST_MASK 0xFE0Cu
#define ST_OPC 0x920Cu

#define IN_OUT_MASK 0xF000u
#define IN_OUT_OPC 0xB000u

#define CPC_MASK 0xFC00u
#define CPC_OPC 0x400u

#define BRNE_MASK 0xFC07u
#define BRNE_OPC 0xF401u

#define RCALL_MASK 0xF000u
#define RCALL_OPC 0xD000u

#define STD_MASK 0xFE04u
#define STD_OPC 0x9200u

#define STS_MASK 0xFE0Fu
#define STS_OPC 0x9200u

#define STD_4_MASK 0xD200u
#define STD_4_OPC 0x8200u

#define CPSE_MASK 0xFC00u
#define CPSE_OPC 0x1000

#define LDY_MASK 0xFE0Cu
#define LDY_OPC 0x9008u

#define LDZ_MASK 0xFE0Cu
#define LDZ_OPC 0x9000u

#define LDX_MASK 0xFE0Cu
#define LDX_OPC 0x900Cu

#define LDD_4_MASK 0xD200u
#define LDD_4_OPC 0x8000u

#define LD_MASK 0xFE0Cu
#define LD_OPC 0x900Cu

//FC00
#define ADC_MASK 0xFC00u
#define ADC_OPT 0x1C00u

#define AND_MASK 0xFC00u
#define AND_OPT 0x2000u

#define ADD_MASK 0xFC00u
#define ADD_OPT 0x0C00u

#define CP_MASK 0xFC00u
#define CP_OPT 0x1400u

#define OR_MASK 0xFC00u
#define OR_OPT 0x2800u

#define SBC_MASK 0xFC00u
#define SBC_OPT 0x0800u

#define MUL_MASK 0xFC00u
#define MUL_OPT 0x9C00u

#define MOV_MASK 0xFC00u
#define MOV_OPT 0x2C00u

#define SUB_MASK 0xFC00u
#define SUB_OPT 0x1800u

//FC07
#define BRGE_MASK 0xFC07u
#define BRGE_OPT 0xF404u

#define BREQ_MASK 0xFC07u
#define BREQ_OPT 0xF001u

#define BRLT_MASK 0xFC07u
#define BRLT_OPT 0xF004u

#define BRPL_MASK 0xFC07u
#define BRPL_OPC 0xF402u

//FE0C
#define JMP_CALL_MASK 0xFE0Cu
#define JMP_CALL_OPC 0x940Cu

//FE0F
#define LDS_MASK 0xFE0Fu
#define LDS_OPC 0x9000u

#define COM_MASK 0xFE0Fu
#define COM_OPT 0x9400u

#define NEG_MASK 0xFE0Fu
#define NEG_OPT 0x9401u

#define ASR_MASK 0xFE0Fu
#define ASR_OPC 0x9405u

#define LSR_MASK 0xFE0Fu
#define LSR_OPC 0x9406u

#define ROR_MASK 0xFE0Fu
#define ROR_OPC 0x9407u

#define INC_MASK 0xFE0Fu
#define INC_OPC 0x9403u

#define DEC_MASK 0xFE0Fu
#define DEC_OPT 0x940Au


//FF00

#define MOVW_MASK 0xFF00u
#define MOVW_OPT 0x0100u

#define SBCI_MASK 0xF000u
#define SBCI_OPT 0x4000u

#define SUBI_MASK 0xF000u
#define SUBI_OPT 0x5000u

#define ANDI_MASK 0xF000u
#define ANDI_OPT 0x7000u

#define ADIW_MASK 0xFF00u
#define ADIW_OPT 0x9600u

#define SBIW_MASK 0xFF00u
#define SBIW_OPC 0x9700u

//other
#define SBRS_MASK 0xFE08u
#define SBRS_OPC 0xFE00u

#define SBRC_MASK 0xFE08u
#define SBRC_OPC 0xFC00u

#define CLI_OPC 0x94F8u

#define BRCS_BRCC_MASK 0xF807u
#define BRCS_BRCC_OPT 0xF000u

#define SBI_MASK 0xFF00
#define SBI_OPC 0x9A00

#define CBI_MASK 0xFF00
#define CBI_OPC 0x9800

#define SBIC_MASK 0xFF00u
#define SBIC_OPC 0x9900u

#define SBIS_MASK 0xFF00u
#define SBIS_OPC 0x9B00u

#define MASK_TEST(inst, mask, opcode) \
        (~(((inst) & (mask)) ^ ~(opcode)))

#define OPCODE_TEST(inst, opcode) \
        (~((inst) ^ ~(opcode)))

#define IN_OUT_IMMEDIATE(inst) \
        (((inst) & 0xFu) | (((inst) >> 5u) & 0x30u))

#define ARITH_RADDR(inst) \
        (((inst) & 0xFu) | (((inst) >> 5u) & 0x10u))

class vbus;

class vcpu {

public:

    explicit vcpu(vbus *bus);
    vcpu(const vcpu &) = delete;
    vcpu &operator=(const vcpu &) = delete;
    vcpu(vcpu &&) = delete;
    vcpu &operator=(vcpu &&) = delete;

    void step();
    void reset();
    void set_memory_map(uint16_t sram_start, uint16_t data_space_size, uint16_t default_sp);
    uint16_t sram_start() const { return sram_start_; }
    uint16_t data_space_size() const { return data_space_size_; }

    uint8_t get_reg(uint8_t r);
    void set_reg(uint8_t r, uint8_t val);
    uint8_t get_sreg() const;
    void set_sreg(uint8_t val);
    uint16_t get_sp() const;
    void set_sp(uint16_t val);
    uint16_t get_pc() const;
    void set_pc(uint16_t val);
    uint64_t get_unknown_opcode_count() const;

    uint64_t total_cycles() const { return total_cycles_; }
    void add_cycles(uint64_t c) { total_cycles_ += c; }
    uint8_t last_cycles() const { return last_cycles_; }

    bool is_sleeping() const { return sleeping_; }
    void set_sleeping(bool s) { sleeping_ = s; }
    bool has_irq_delay() const { return irq_delay_; }
    bool interrupts_enabled() const { return (*cpu_state.sreg & I) != 0u; }
    void set_sleep_enable_callback(std::function<bool()> cb) { sleep_enable_cb_ = std::move(cb); }
    void set_active_jit_budget(int32_t *ptr) { active_jit_budget_ = ptr; }
    void request_jit_break() {
        jit_break_ = true;
        if (active_jit_budget_) *active_jit_budget_ = 0;
    }
    bool consume_jit_break() { bool b = jit_break_; jit_break_ = false; return b; }
    void enter_interrupt(uint16_t vector_word_addr);

    // Helpers for JIT backend (flash read, direct RAM base, C-fallback step/memory)
    uint16_t fetch_flash_word(uint16_t addr);
    uint8_t *ram_base() const;
    uint8_t read_data_byte(uint16_t addr);
    void write_data_byte(uint16_t addr, uint8_t val);
    uint16_t step_from_pc(uint16_t pc);

    struct {
        uint8_t *sreg = nullptr; //Status Register Pointer
        uint8_t *spl = nullptr;  //Stack Pointer Low Byte
        uint8_t *sph = nullptr;  //Stack Pointer High Byte
        uint16_t pc = 0x00;      //Program Counter
    } cpu_state;

private:

    vbus *bus = nullptr;
    uint8_t *ram_ptr = nullptr;
    static constexpr uint64_t kMaxDiagLogs = 64u;
    uint64_t unknown_opcode_count = 0;
    uint64_t oob_log_count_ = 0;
    uint64_t total_cycles_ = 0;
    uint8_t last_cycles_ = 0;
    uint16_t sram_start_ = 0x0060u;
    uint16_t data_space_size_ = 0x0860u;
    uint16_t default_sp_ = 0x0000u;
    bool sleeping_ = false;
    bool irq_delay_ = false;
    bool jit_break_ = false;
    int32_t *active_jit_budget_ = nullptr;
    std::function<bool()> sleep_enable_cb_;

    uint16_t *mem_cache[MEM_CACHE_SIZE]{}; //pointer arr
    std::function<void (int, uint16_t*)> in_cb_cache[IO_CACHE_SIZE]{};
    std::function<void (int, uint16_t)> out_cb_cache[IO_CACHE_SIZE]{};

    ///Status Register
    enum SREG_F {
        I = (1u << 7u), //Global Interrupt Enable
        T = (1u << 6u), //Bit Copy Storage
        H = (1u << 5u), //Half Carry Flag
        S = (1u << 4u), //Sign Bit, S = N ⊕ V
        V = (1u << 3u), //Two’s Complement Overflow Flag
        N = (1u << 2u), //Negative Flag
        Z = (1u << 1u), //Zero Flag
        C = (1u << 0u)  //Carry Flag
    };

    enum REGISTER {
        R0,
        R1,
        R2,
        R3,
        R4,
        R5,
        R6,
        R7,
        R8,
        R9,
        R10,
        R11,
        R12,
        R13,
        R14,
        R15,
        R16,
        R17,
        R18,
        R19,
        R20,
        R21,
        R22,
        R23,
        R24,
        R25,
        R26,
        R27,
        R28,
        R29,
        R30,
        R31
    };

    uint16_t fetch_app(uint16_t addr);

    uint8_t fetch_data(uint16_t addr);
    uint16_t fetch_data16(uint16_t addr);
    void store_data(uint16_t addr, uint8_t val);
    void store_data16(uint16_t addr, uint16_t val);

    inline void io_out(uint16_t bus_addr, uint16_t val);
    inline bool io_in(uint16_t bus_addr, uint16_t *val);

    inline uint8_t load_from_data(uint16_t addr);
    inline uint16_t load_from_data16(uint16_t addr);
    inline void store_to_data(uint16_t addr, uint8_t val);
    inline void store_to_data16(uint16_t addr, uint16_t val);

    inline uint8_t load_from_io(uint16_t addr);
    inline void store_to_io(uint16_t addr, uint8_t val);

    inline uint8_t load_from_reg(uint16_t addr);
    inline uint16_t load_from_reg16(uint16_t addr);

    inline void store_to_reg(uint16_t addr, uint8_t val);
    inline void store_to_reg16(uint16_t addr, uint16_t val);

    void alu(uint16_t a, uint16_t b, uint8_t *sreg, uint16_t (&r)[ALU_CMDS], uint16_t (&sreg_res)[ALU_CMDS]);
    uint16_t alu(int cmd, uint16_t a, uint16_t b, uint8_t *sreg);

    static bool is_two_word_inst(uint16_t inst);

    /// instructions:

    inline void movw(uint16_t inst);
    inline void nop(uint16_t inst);
    inline void add(uint16_t inst);
    inline void adc(uint16_t inst);

    inline void sbi_cbi(uint16_t inst);

    inline void cp_cpc(uint16_t inst, int cmd);
    inline void cpi(uint16_t inst);
    inline void cpse(uint16_t inst);
    inline void eor(uint16_t inst);

    inline void subi_sbci(uint16_t inst, int cmd);
    inline void asr(uint16_t inst);
    inline void lsr(uint16_t inst);
    inline void ror(uint16_t inst);

    inline void adiw_sbiw(uint16_t inst);
    inline void adiw(uint16_t inst);
    inline void sbiw(uint16_t inst);

    inline void cli(uint16_t inst);
    inline void bset_bclr(uint16_t inst);
    inline void swap_op(uint16_t inst);
    inline void bst_bld(uint16_t inst);
    inline void muls(uint16_t inst);
    inline void ijmp_icall(uint16_t inst);
    inline void reti(uint16_t inst);
    inline void brbs_brbc(uint16_t inst);

    inline void pop(uint16_t inst);
    inline void push(uint16_t inst);
    inline void pop_push(uint16_t inst);

    inline void in_out(uint16_t inst);

    inline void rjmp(uint16_t inst);
    inline void rcall(uint16_t inst);

    inline void ldi(uint16_t inst);
    inline void ldd_4(uint16_t inst);
    inline void ldx(uint16_t inst);
    inline void ldy(uint16_t inst);
    inline void ldz_lds(uint16_t inst);

    inline void lpm(uint16_t inst);
    inline void lds(uint16_t inst);

    inline void st(uint16_t inst);
    inline void sts(uint16_t inst);
    inline void std_sts(uint16_t inst);
    inline void std_4(uint16_t inst);

    inline void jmp_call(uint16_t inst);
    inline void ret(uint16_t inst);

    inline void and_(uint16_t inst);
    inline void andi(uint16_t inst);
    inline void or_(uint16_t inst);
    inline void ori(uint16_t inst);
    inline void sbc(uint16_t inst);

    inline void mul(uint16_t inst);
    inline void mov(uint16_t inst);

    inline void sub(uint16_t inst);
    inline void inc(uint16_t inst);
    inline void dec(uint16_t inst);

    inline void com(uint16_t inst);

    inline void neg(uint16_t inst);

    inline void breq(uint16_t inst);
    inline void brlt(uint16_t inst);
    inline void brge(uint16_t inst);
    inline void brcs_brcc(uint16_t inst);
    inline void brne(uint16_t inst);
    inline void brpl(uint16_t inst);
    inline void sbrs_sbrc(uint16_t inst);

    inline void sbic_sbis(uint16_t inst);
    inline void mulsu_fmul(uint16_t inst);


    //util:
    static inline void swap_bytes(uint16_t &val);

};
