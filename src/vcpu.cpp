#ifdef __clang__
#pragma clang diagnostic push
#pragma ide diagnostic ignored "hicpp-signed-bitwise"
#endif
#include <cassert>
#include <cstdio>
#include "vcpu.h"
#include "vbus.h"
#include "vsram.h"

namespace {

inline int16_t sign_extend_12(uint16_t val) {
    val &= 0x0FFFu;
    return (val & 0x0800u) ? static_cast<int16_t>(val | 0xF000u) : static_cast<int16_t>(val);
}

inline int8_t sign_extend_7(uint16_t val) {
    val &= 0x007Fu;
    return (val & 0x0040u) ? static_cast<int8_t>(val | 0x80u) : static_cast<int8_t>(val);
}

} // namespace

vcpu::vcpu(vbus *bus) {
    this->bus = bus;

    //Stack Pointer setzen (byte-granular, um unaligned uint16_t*-Zugriffe zu vermeiden)
    uint16_t *p = nullptr;
    bus->bus_load_info(OFFSET_TO_SRAM + OFFSET_TO_IOREG + SPL, &p);
    assert(p != nullptr);
    uint8_t *base = reinterpret_cast<uint8_t *>(p);
    ram_ptr = base;
    cpu_state.spl = base + OFFSET_TO_IOREG + SPL;
    cpu_state.sph = base + OFFSET_TO_IOREG + SPH;

    //Status Register setzen
    bus->bus_load_info(OFFSET_TO_SRAM + OFFSET_TO_IOREG + SREG, &p);
    assert(p != nullptr);
    cpu_state.sreg = reinterpret_cast<uint8_t *>(p) + OFFSET_TO_IOREG + SREG;

#ifdef ATMEGAVM_TRACE
    //store i/o
    *cpu_state.sreg = 0xFF;
    store_to_io(SREG, 0x00);
    assert(*cpu_state.sreg == 0x00);

    //load i/o
    *cpu_state.sreg = 0xff;
    uint8_t val = load_from_io(SREG);
    assert(val == 0xff);
    *cpu_state.sreg = 0x00;

    store_to_data(0x15Eu, 0xFFu);
    uint8_t *p3 = reinterpret_cast<uint8_t *>(p) + 0x15Eu;
    assert(*p3 == 0xFFu);
    *p3 = 0x00u;
#endif
}

void vcpu::set_memory_map(uint16_t sram_start, uint16_t data_space_size, uint16_t default_sp) {
    constexpr uint16_t kMaxDataSpace = static_cast<uint16_t>(MAX_DATA_SPACE_SIZE);
    constexpr uint16_t kMaxIoEnd = static_cast<uint16_t>(OFFSET_TO_IOREG + IO_CACHE_SIZE);
    data_space_size_ = (data_space_size > kMaxDataSpace) ? kMaxDataSpace : data_space_size;
    sram_start_ = (sram_start > kMaxIoEnd) ? kMaxIoEnd : sram_start;
    if (sram_start_ > data_space_size_) {
        sram_start_ = data_space_size_;
    }
    default_sp_ = default_sp;
    for (auto &f : in_cb_cache) f = nullptr;
    for (auto &f : out_cb_cache) f = nullptr;
    for (auto &p : mem_cache) p = nullptr;
    set_sp(default_sp_);
}

void vcpu::reset() {
    cpu_state.pc = 0x0000u;
    set_sreg(0x00u);
    set_sp(default_sp_);
    for (uint8_t r = 0; r < GPREG_SIZE; ++r) {
        store_to_reg(r, 0x00u);
    }
    unknown_opcode_count = 0;
    oob_log_count_ = 0;
    total_cycles_ = 0;
    last_cycles_ = 0;
    sleeping_ = false;
    irq_delay_ = false;
    jit_break_ = false;
}

void vcpu::enter_interrupt(uint16_t vector_word_addr) {
    sleeping_ = false;
    uint16_t ret_addr = cpu_state.pc & 0x3FFFu;
    uint16_t sp = get_sp();
    store_to_data(sp, static_cast<uint8_t>(ret_addr & 0xFFu));
    store_to_data(static_cast<uint16_t>(sp - 1u), static_cast<uint8_t>((ret_addr >> 8u) & 0xFFu));
    set_sp(static_cast<uint16_t>(sp - 2u));
    SET_BIT(*cpu_state.sreg, SREG_I_I, 0u);
    cpu_state.pc = vector_word_addr & 0x3FFFu;
    irq_delay_ = false;
    last_cycles_ = 4u;
    total_cycles_ += 4u;
}

uint8_t vcpu::get_reg(uint8_t r) {
    return load_from_reg(r & 0x1Fu);
}

void vcpu::set_reg(uint8_t r, uint8_t val) {
    store_to_reg(r & 0x1Fu, val);
}

uint8_t vcpu::get_sreg() const {
    return *cpu_state.sreg;
}

void vcpu::set_sreg(uint8_t val) {
    *cpu_state.sreg = val;
}

uint16_t vcpu::get_sp() const {
    return static_cast<uint16_t>(*cpu_state.spl) |
           (static_cast<uint16_t>(*cpu_state.sph) << 8u);
}

void vcpu::set_sp(uint16_t val) {
    *cpu_state.spl = static_cast<uint8_t>(val & 0xFFu);
    *cpu_state.sph = static_cast<uint8_t>((val >> 8u) & 0xFFu);
}

uint16_t vcpu::get_pc() const {
    return cpu_state.pc;
}

void vcpu::set_pc(uint16_t val) {
    cpu_state.pc = val & 0x3FFFu;
}

uint64_t vcpu::get_unknown_opcode_count() const {
    return unknown_opcode_count;
}

uint16_t vcpu::fetch_flash_word(uint16_t addr) {
    return fetch_app(addr);
}

uint8_t *vcpu::ram_base() const {
    return ram_ptr;
}

uint8_t vcpu::read_data_byte(uint16_t addr) {
    return load_from_data(addr);
}

void vcpu::write_data_byte(uint16_t addr, uint8_t val) {
    store_to_data(addr, val);
}

uint16_t vcpu::step_from_pc(uint16_t pc) {
    cpu_state.pc = pc & 0x3FFFu;
    step();
    return cpu_state.pc;
}

bool vcpu::is_two_word_inst(uint16_t inst) {
    // 32-bit (2-word) AVR instructions on ATmega32: JMP, CALL, LDS, STS
    return !MASK_TEST(inst, JMP_CALL_MASK, JMP_CALL_OPC) ||
           !MASK_TEST(inst, LDS_MASK, LDS_OPC) ||
           !MASK_TEST(inst, STS_MASK, STS_OPC);
}

static uint8_t estimate_avr_cycles(uint16_t inst, uint16_t old_pc, uint16_t new_pc) {
    if ((inst & 0xFE0Eu) == 0x940Cu) return 3u; // JMP
    if ((inst & 0xFE0Eu) == 0x940Eu) return 4u; // CALL
    if (inst == RET_OPC || inst == RETI_OPC) return 4u;
    if ((inst & 0xF000u) == 0xD000u || inst == ICALL_OPC) return 3u; // RCALL / ICALL
    if ((inst & 0xF000u) == 0xC000u || inst == IJMP_OPC) return 2u;  // RJMP / IJMP
    if (inst == 0x95C8u || (inst & 0xFE0Fu) == 0x9004u || (inst & 0xFE0Fu) == 0x9005u) return 3u; // LPM
    if ((inst & 0xF800u) == 0xF000u) { // BRBS / BRBC
        return (new_pc != ((old_pc + 1u) & 0x3FFFu)) ? 2u : 1u;
    }
    if ((inst & 0xFC00u) == 0x1000u || (inst & 0xFD00u) == 0x9900u || (inst & 0xFC08u) == 0xFC00u) {
        uint16_t delta = static_cast<uint16_t>((new_pc - old_pc) & 0x3FFFu);
        return (delta <= 1u) ? 1u : ((delta == 2u) ? 2u : 3u); // CPSE/SBIC/SBIS/SBRC/SBRS
    }
    if ((inst & 0xFC00u) == 0x9800u) return 2u; // SBI / CBI
    if ((inst & 0xFE00u) == 0x9600u) return 2u; // ADIW / SBIW
    if ((inst & 0xFC00u) == 0x9C00u || (inst & 0xFE00u) == 0x0200u) return 2u; // MUL*
    if ((inst & 0xD000u) == 0x8000u || (inst & 0xFC00u) == 0x9000u) return 2u; // LD/ST/LDS/STS/PUSH/POP
    return 1u;
}

void vcpu::step() {
    if (sleeping_) {
        last_cycles_ = 1u;
        total_cycles_ += 1u;
        return;
    }
    irq_delay_ = false;
    const uint16_t old_pc = cpu_state.pc;
    uint16_t inst = fetch_app(old_pc);

#ifdef ATMEGAVM_TRACE
    swap_bytes(inst);
    uint16_t gcc_opcode = inst;
    swap_bytes(inst);
    uint16_t gcc_addr_8 = cpu_state.pc << 1u;
    uint16_t SP = get_sp();
    DEBUG_PRINT("%03x: \t %04x \t \t ", gcc_addr_8, gcc_opcode);
    DEBUG_PRINT("\tS:%c%c%c%c %c%c%c%c SP:%i", BYTE_TO_BINARY(*cpu_state.sreg), SP);
#endif

    uint16_t ret_v = OPCODE_TEST(inst, RET_OPC);                            //1001 0101 0000 1000
    uint16_t reti_v = OPCODE_TEST(inst, RETI_OPC);                          //1001 0101 0001 1000
    uint16_t ijmp_v = OPCODE_TEST(inst, IJMP_OPC);                          //1001 0100 0000 1001
    uint16_t icall_v = OPCODE_TEST(inst, ICALL_OPC);                        //1001 0101 0000 1001
    uint16_t sleep_v = OPCODE_TEST(inst, SLEEP_OPC);                        //1001 0101 1000 1000
    uint16_t wdr_v = OPCODE_TEST(inst, WDR_OPC);                            //1001 0101 1010 1000
    uint16_t bset_bclr_v = MASK_TEST(inst, BSET_BCLR_MASK, BSET_BCLR_OPC);  //1001 0100 xsss 1000
    uint16_t swap_v = MASK_TEST(inst, SWAP_MASK, SWAP_OPC);                 //1001 010d dddd 0010
    uint16_t bst_bld_v = MASK_TEST(inst, BST_BLD_MASK, BST_BLD_OPC);        //1111 10xd dddd 0bbb
    uint16_t muls_v = MASK_TEST(inst, MULS_MASK, MULS_OPC);                 //0000 0010 dddd rrrr
    uint16_t brbs_brbc_v = MASK_TEST(inst, BRBS_BRBC_MASK, BRBS_BRBC_OPC);  //1111 0xkk kkkk ksss
    uint16_t cli_v = OPCODE_TEST(inst, CLI_OPC);                            //1001 0100 1111 1000

    uint16_t jmp_call_v = MASK_TEST(inst, JMP_CALL_MASK, JMP_CALL_OPC);     //1001 010 ...
    uint16_t rcall_v = MASK_TEST(inst, RCALL_MASK, RCALL_OPC);              //1101 ...
    uint16_t rjmp_v = MASK_TEST(inst, RJMP_MASK, RJMP_OPC);                 //1100 ...

    uint16_t in_out_v = MASK_TEST(inst, IN_OUT_MASK, IN_OUT_OPC);           //1011 ...

    uint16_t eor_v = MASK_TEST(inst, EOR_MASK, EOR_OPC);                    //0010 01 ...
    uint16_t and_v = MASK_TEST(inst, AND_MASK, AND_OPT);                    //0010 00 ...
    uint16_t andi_v = MASK_TEST(inst, ANDI_MASK, ANDI_OPT);                 //0111 ...

    uint16_t sbiw_v = MASK_TEST(inst, SBIW_MASK, SBIW_OPC);                 //1001 0111 ...
    uint16_t adiw_v = MASK_TEST(inst, ADIW_MASK, ADIW_OPT);                 //1001 0110

    uint16_t or_v = MASK_TEST(inst, OR_MASK, OR_OPT);                       //0110 ...

    uint16_t sbc_v = MASK_TEST(inst, SBC_MASK, SBC_OPT);                    //0000 10
    uint16_t sub_v = MASK_TEST(inst, SUB_MASK, SUB_OPT);                    //0001 10
    uint16_t adc_v = MASK_TEST(inst, ADC_MASK, ADC_OPT);                    //0001 11
    uint16_t add_v = MASK_TEST(inst, ADD_MASK, ADD_OPT);                    //0000 11

    uint16_t mul_v = MASK_TEST(inst, MUL_MASK, MUL_OPT);                    //1001 11
    uint16_t inc_v = MASK_TEST(inst, INC_MASK, INC_OPC);                    //1001 010d dddd 0011
    uint16_t dec_v = MASK_TEST(inst, DEC_MASK, DEC_OPT);                    //1001 010d dddd 1010
    uint16_t com_v = MASK_TEST(inst, COM_MASK, COM_OPT);                    //1001 010d dddd 0000
    uint16_t neg_v = MASK_TEST(inst, NEG_MASK, NEG_OPT);                    //1001 010d dddd 0001
    uint16_t asr_v = MASK_TEST(inst, ASR_MASK, ASR_OPC);                    //1001 010d dddd 0101
    uint16_t lsr_v = MASK_TEST(inst, LSR_MASK, LSR_OPC);                    //1001 010d dddd 0110
    uint16_t ror_v = MASK_TEST(inst, ROR_MASK, ROR_OPC);                    //1001 010d dddd 0111

    uint16_t cpi_v = MASK_TEST(inst, CPI_MASK, CPI_OPC);                    //0011
    uint16_t cpc_v = MASK_TEST(inst, CPC_MASK, CPC_OPC);                    //0000 01
    uint16_t cp_v = MASK_TEST(inst, CP_MASK, CP_OPT);                       //0001 01
    uint16_t cpse_v = MASK_TEST(inst, CPSE_MASK, CPSE_OPC);                 //0001 00rd dddd rrrr

    uint16_t ldi_v = MASK_TEST(inst, LDI_MASK, LDI_OPC);                    //1110 ...

    uint16_t lpm_v_1 = OPCODE_TEST(inst, LPM_1_OPC);                        //1001 0101 1100 1000
    uint16_t lpm_v_2 = MASK_TEST(inst, LPM_MASK, LPM_2_OPC);                //1001 000d dddd 0100
    uint16_t lpm_v_3 = MASK_TEST(inst, LPM_MASK, LPM_3_OPC);                //1001 000d dddd 0101



    uint16_t pop_push_v = MASK_TEST(inst, POP_PUSH_MASK, POP_PUSH_OPC);     //1001 000d dddd 1111
    uint16_t st_v = MASK_TEST(inst, ST_MASK, ST_OPC);                       //1001 001d dddd 1111

    uint16_t ldd_4_v = MASK_TEST(inst, LDD_4_MASK, LDD_4_OPC);              //10q0 qq0d dddd 1qqq
                                                                            //10q0 qq0d dddd 0qqq

    uint16_t ldd_y = MASK_TEST(inst, LDY_MASK, LDY_OPC);                    //1001 000d dddd 1001 Y+
                                                                            //1001 000d dddd 1010 -Y

    uint16_t ldd_z = MASK_TEST(inst, LDZ_MASK, LDZ_OPC);                     //1001 000d dddd 0001 Z+
                                                                            //1001 000d dddd 0010 -Z

    uint16_t lds_v = MASK_TEST(inst, LDS_MASK, LDS_OPC);                    //1001 000d dddd 0000
    (void) lds_v;


    uint16_t ldx_v = MASK_TEST(inst, LDX_MASK, LDX_OPC);                                                                   //1001 000d dddd 1010

    uint16_t std_v = MASK_TEST(inst, STD_MASK, STD_OPC);                    //1000 001r rrrr 1000
                                                                            //1000 001r rrrr 0000

    uint16_t std_4_v = MASK_TEST(inst, STD_4_MASK, STD_4_OPC);              //10q0 qq1r rrrr 1qqq
                                                                            //10q0 qq1r rrrr 0qqq

    uint16_t movw_v = MASK_TEST(inst, MOVW_MASK, MOVW_OPT);                 //0000 0001 dddd rrrr
    uint16_t mov_v = MASK_TEST(inst, MOV_MASK, MOV_OPT);                    //0010 11rd dddd rrrr

    uint16_t subi_v = MASK_TEST(inst, SUBI_MASK, SUBI_OPT);                 //0101 ...
    uint16_t sbci_v = MASK_TEST(inst, SBCI_MASK, SBCI_OPT);                 //0100 ...

    uint16_t brcs_brcc_v = MASK_TEST(inst, BRCS_BRCC_MASK, BRCS_BRCC_OPT);  //1111 00kk kkkk k000
                                                                            //1111 01kk kkkk k000

    uint16_t breq_v = MASK_TEST(inst, BREQ_MASK, BREQ_OPT);                 //1111 00kk kkkk k001
    uint16_t brlt_v = MASK_TEST(inst, BRLT_MASK, BRLT_OPT);                 //1111 00kk kkkk k100

    uint16_t brne_v = MASK_TEST(inst, BRNE_MASK, BRNE_OPC);                 //1111 01kk kkkk k001
    uint16_t brpl_v = MASK_TEST(inst, BRPL_MASK, BRPL_OPC);                 //1111 01kk kkkk k010
    uint16_t brge_v = MASK_TEST(inst, BRGE_MASK, BRGE_OPT);                 //1111 01kk kkkk k100

    uint16_t sbrs_v = MASK_TEST(inst, SBRS_MASK, SBRS_OPC);                 //1111 111r rrrr 0bbb
    uint16_t sbrc_v = MASK_TEST(inst, SBRC_MASK, SBRC_OPC);                 //1111 110r rrrr 0bbb


    uint16_t ori_v = MASK_TEST(inst, ORI_MASK, ORI_OPC);
    uint16_t sbi_v = MASK_TEST(inst, SBI_MASK, SBI_OPC);
    uint16_t cbi_v = MASK_TEST(inst, CBI_MASK, CBI_OPC);

    uint16_t sbic_v = MASK_TEST(inst, SBIC_MASK, SBIC_OPC);
    uint16_t sbis_v = MASK_TEST(inst, SBIS_MASK, SBIS_OPC);

#ifdef ATMEGAVM_TRACE
    if (gcc_addr_8 == 0x148) {
        DEBUG_PRINT("");
    }
#endif

    const uint8_t low_nibble = static_cast<uint8_t>(inst & 0x0Fu);
    const bool valid_std_sts = (low_nibble == 0x0u || low_nibble == 0x1u || low_nibble == 0x2u ||
                                low_nibble == 0x9u || low_nibble == 0xAu);
    const bool valid_ldy = (low_nibble == 0x9u || low_nibble == 0xAu);
    const bool valid_ldz_lds = (low_nibble == 0x0u || low_nibble == 0x1u || low_nibble == 0x2u);

    if (!inst) {
        nop(inst);
    } else if (!jmp_call_v) {
        jmp_call(inst);
        goto end;
    } else if (!in_out_v) {
        in_out(inst);
    } else if (!ldi_v) {
        ldi(inst);
    } else if (!ret_v) {
        ret(inst);
        goto end;
    } else if (!reti_v) {
        reti(inst);
        goto end;
    } else if (!ijmp_v || !icall_v) {
        ijmp_icall(inst);
        goto end;
    } else if (!sleep_v) {
        if (!sleep_enable_cb_ || sleep_enable_cb_()) {
            sleeping_ = true;
            request_jit_break();
        }
    } else if (!wdr_v) {
        nop(inst);
    } else if (!rjmp_v) {
        rjmp(inst);
    } else if (!lpm_v_1 || !lpm_v_2 || !lpm_v_3) {
        lpm(inst);
    } else if (!pop_push_v) {
        pop_push(inst);
    } else if (!st_v) {
        st(inst);
    } else if (!cpi_v) {
        cpi(inst);
    } else if (!cpc_v) {
        cp_cpc(inst, ALU_CPC);
    } else if (!cp_v) {
        cp_cpc(inst, ALU_CP);
    } else if (!brne_v) {
        brne(inst);
    } else if (!eor_v) {
        eor(inst);
    } else if (!rcall_v) {
        rcall(inst);
    } else if (!std_v && valid_std_sts) {
        std_sts(inst);
    } else if (!movw_v) {
        movw(inst);
    } else if (!subi_v) {
        subi_sbci(inst, ALU_SUB);
    } else if (!sbci_v) {
        subi_sbci(inst, ALU_SBC);
    } else if (!and_v) {
        and_(inst);
    } else if (!sbiw_v) {
        sbiw(inst);
    } else if (!adiw_v) {
        adiw(inst);
    } else if (!adc_v) {
        adc(inst);
    } else if (!add_v) {
        add(inst);
    } else if (!brcs_brcc_v) {
        brcs_brcc(inst);
    } else if (!or_v) {
        or_(inst);
    } else if (!sbc_v) {
        sbc(inst);
    } else if (!mul_v) {
        mul(inst);
    } else if (!mov_v) {
        mov(inst);
    } else if (!sub_v) {
        sub(inst);
    } else if (!inc_v) {
        inc(inst);
    } else if (!dec_v) {
        dec(inst);
    } else if (!com_v) {
        com(inst);
    } else if (!brge_v) {
        brge(inst);
    } else if (!neg_v) {
        neg(inst);
    } else if (!breq_v) {
        breq(inst);
    } else if (!brlt_v) {
        brlt(inst);
    } else if (!brpl_v) {
        brpl(inst);
    } else if (!ldd_y && valid_ldy) {
        ldy(inst);
    } else if (!ldd_z && valid_ldz_lds) {
        ldz_lds(inst);
    } else if (!cli_v) {
        cli(inst);
    } else if (!bset_bclr_v) {
        bset_bclr(inst);
    } else if (!swap_v) {
        swap_op(inst);
    } else if (!bst_bld_v) {
        bst_bld(inst);
    } else if (!muls_v) {
        muls(inst);
    } else if (!brbs_brbc_v) {
        brbs_brbc(inst);
    } else if (!ldd_4_v) {
        ldd_4(inst);
    } else if (!std_4_v) {
        std_4(inst);
    } else if (!sbrs_v) {
        sbrs_sbrc(inst);
    } else if (!sbrc_v) {
        sbrs_sbrc(inst);
    } else if (!sbic_v || !sbis_v) {
        sbic_sbis(inst);
    } else if (!andi_v) {
        andi(inst);
    } else if (!asr_v) {
        asr(inst);
    } else if (!lsr_v){
        lsr(inst);
    } else if (!ror_v) {
        ror(inst);
    } else if (!cpse_v) {
        cpse(inst);
    } else if(!ori_v) {
        ori(inst);
    } else if(!sbi_v) {
        sbi_cbi(inst);
    } else if(!cbi_v) {
        sbi_cbi(inst);
    } else if(!ldx_v) {
        ldx(inst);
    } else if ((inst & 0xFF00u) == 0x0300u) {
        mulsu_fmul(inst);
    } else {
        unknown_opcode_count++;
        if (unknown_opcode_count <= kMaxDiagLogs) {
            fprintf(stderr, "vcpu: unimplemented opcode 0x%04x at PC=0x%04x (byte 0x%04x)\n",
                    inst, cpu_state.pc, static_cast<unsigned>(cpu_state.pc) << 1u);
            if (unknown_opcode_count == kMaxDiagLogs) {
                fprintf(stderr, "vcpu: suppressing further unimplemented opcode warnings.\n");
            }
        }
    }

    cpu_state.pc = (cpu_state.pc + 1u) & 0x3FFFu;
    end:
    last_cycles_ = estimate_avr_cycles(inst, old_pc, cpu_state.pc);
    total_cycles_ += last_cycles_;
    DEBUG_PRINT("\n");
#ifdef ATMEGAVM_TRACE
    if (gcc_addr_8 == 0x3a8) {
        DEBUG_PRINT("");
    }
#endif
}

uint16_t vcpu::fetch_app(uint16_t addr) {
    addr &= 0x3FFFu; // ATmega32 Flash: 16K words (14-bit word address)
    uint16_t *p;
    uint16_t ret = 0;

    p = mem_cache[addr >> PAGE_OFFSET];

    if (p == nullptr) {
        bus->bus_load_info(addr, &mem_cache[addr >> PAGE_OFFSET]);
        p = mem_cache[addr >> PAGE_OFFSET];
        if (!p) {
            bus->bus_load(addr, &ret);
            swap_bytes(ret);
            return ret;
        }
    }

    uint16_t f = addr & 0xffu;
    auto *pf = p + f;
    ret = *(pf);
    swap_bytes(ret);
    return ret;
}

uint8_t vcpu::fetch_data(uint16_t addr) {
    uint8_t *p;
    uint16_t ret = 0;

    p = reinterpret_cast<uint8_t *>(mem_cache[addr >> PAGE_OFFSET]);

    if (p == nullptr) {
        bus->bus_load_info(addr, &mem_cache[addr >> PAGE_OFFSET]);
        p = reinterpret_cast<uint8_t *>(mem_cache[addr >> PAGE_OFFSET]);
        if (!p) {
            bus->bus_load(addr, &ret);
            return static_cast<uint8_t>(ret);
        }
    }

    uint8_t f = addr & 0xffu;
    auto *pf = p + f;
    return *pf;
}

uint16_t vcpu::fetch_data16(uint16_t addr) {
    // Byte-by-byte little-endian read avoids unaligned pointer UB and page-boundary overflow
    uint16_t lo = fetch_data(addr);
    uint16_t hi = fetch_data(static_cast<uint16_t>(addr + 1u));
    return lo | static_cast<uint16_t>(hi << 8u);
}

void vcpu::store_data(uint16_t addr, uint8_t val) {
    uint8_t *p;
    uint16_t _val = val;

    p = reinterpret_cast<uint8_t *>(mem_cache[addr >> PAGE_OFFSET]);
    if (p == nullptr) {
        bus->bus_store_info(addr, &mem_cache[addr >> PAGE_OFFSET]);
        p = reinterpret_cast<uint8_t *>(mem_cache[addr >> PAGE_OFFSET]);
        if (!p) {
            bus->bus_store(addr, _val);
            return;
        }
    }

    uint8_t f = addr & 0xffu;
    auto *pf = p + f;
    *pf = val;
}

void vcpu::store_data16(uint16_t addr, uint16_t val) {
    // Byte-by-byte little-endian write avoids unaligned pointer UB and page-boundary overflow
    store_data(addr, static_cast<uint8_t>(val & 0xFFu));
    store_data(static_cast<uint16_t>(addr + 1u), static_cast<uint8_t>((val >> 8u) & 0xFFu));
}

uint8_t vcpu::load_from_data(uint16_t addr) {
    if (addr >= data_space_size_) {
        if (++oob_log_count_ <= kMaxDiagLogs) {
            fprintf(stderr, "vcpu: data read out of bounds at 0x%04x (PC=0x%04x)\n", addr, cpu_state.pc);
            if (oob_log_count_ == kMaxDiagLogs) {
                fprintf(stderr, "vcpu: suppressing further data OOB warnings.\n");
            }
        }
        return 0x00u;
    }
    uint16_t v = 0;
    if (io_in(addr, &v)) {
        return static_cast<uint8_t>(v);
    }
    return fetch_data(static_cast<uint16_t>(OFFSET_TO_SRAM + addr));
}

void vcpu::store_to_data(uint16_t addr, uint8_t val) {
    if (addr >= data_space_size_) {
        if (++oob_log_count_ <= kMaxDiagLogs) {
            fprintf(stderr, "vcpu: data write out of bounds at 0x%04x (PC=0x%04x)\n", addr, cpu_state.pc);
            if (oob_log_count_ == kMaxDiagLogs) {
                fprintf(stderr, "vcpu: suppressing further data OOB warnings.\n");
            }
        }
        return;
    }
    if (addr == OFFSET_TO_IOREG + SREG) {
        uint8_t old_s = *cpu_state.sreg;
        store_data(static_cast<uint16_t>(OFFSET_TO_SRAM + addr), val);
        if ((val & I) && !(old_s & I)) {
            irq_delay_ = true;
            request_jit_break();
        }
        return;
    }
    uint16_t v = val;
    io_out(addr, v);

    store_data(static_cast<uint16_t>(OFFSET_TO_SRAM + addr), val);
}

bool vcpu::io_in(uint16_t bus_addr, uint16_t *val) {
    assert(val);

    if (bus_addr >= OFFSET_TO_IOREG && bus_addr < sram_start_ &&
        (bus_addr < OFFSET_TO_IOREG + SPL || bus_addr > OFFSET_TO_IOREG + SREG)) { //ausgenommen: SREG, SPH, SPL
        uint8_t io_addr = static_cast<uint8_t>(bus_addr - OFFSET_TO_IOREG);
        std::function<void(int, uint16_t *)> fun = in_cb_cache[io_addr];

        if (!fun) {
            bus->bus_in_info(io_addr, &fun);
            if (fun) {
                in_cb_cache[io_addr] = fun;
            }
        }
        if (fun) {
            fun(io_addr, val);
            return true;
        }
    }
    return false;
}

void vcpu::io_out(uint16_t bus_addr, uint16_t val) {
    if (bus_addr >= OFFSET_TO_IOREG && bus_addr < sram_start_ &&
        (bus_addr < OFFSET_TO_IOREG + SPL || bus_addr > OFFSET_TO_IOREG + SREG)) { //ausgenommen: SREG, SPH, SPL
        uint8_t io_addr = static_cast<uint8_t>(bus_addr - OFFSET_TO_IOREG);
        std::function<void(int, uint16_t)> fun = out_cb_cache[io_addr];

        if (!fun) {
            bus->bus_out_info(io_addr, &fun);
            if (fun) {
                out_cb_cache[io_addr] = fun;
            }
        }
        if (fun) {
            fun(io_addr, val);
        }
    }
}

void vcpu::store_to_data16(uint16_t addr, uint16_t val) {
    if (addr + 1u >= data_space_size_) {
        fprintf(stderr, "vcpu: data16 write out of bounds at 0x%04x (PC=0x%04x)\n", addr, cpu_state.pc);
        return;
    }
    store_data16(static_cast<uint16_t>(OFFSET_TO_SRAM + addr), val);
}

void vcpu::store_to_io(uint16_t addr, uint8_t val) {
    store_to_data(OFFSET_TO_IOREG + addr, val);
}

uint8_t vcpu::load_from_io(uint16_t addr) {
    return load_from_data(OFFSET_TO_IOREG + addr);
}

void vcpu::store_to_reg(uint16_t addr, uint8_t val) {
    store_data(OFFSET_TO_SRAM + addr, val);
}

void vcpu::store_to_reg16(uint16_t addr, uint16_t val) {
    store_data16(OFFSET_TO_SRAM + addr, val);
}

uint8_t vcpu::load_from_reg(uint16_t addr) {
    return fetch_data(OFFSET_TO_SRAM + addr);
}

uint16_t vcpu::load_from_reg16(uint16_t addr) {
    return fetch_data16(OFFSET_TO_SRAM + addr);
}

uint16_t vcpu::load_from_data16(uint16_t addr) {
    if (addr + 1u >= data_space_size_) {
        fprintf(stderr, "vcpu: data16 read out of bounds at 0x%04x (PC=0x%04x)\n", addr, cpu_state.pc);
        return 0x0000u;
    }
    return fetch_data16(static_cast<uint16_t>(OFFSET_TO_SRAM + addr));
}

uint16_t vcpu::alu(int cmd, uint16_t a, uint16_t b, uint8_t *sreg) {
    uint8_t s = *sreg;
    const uint8_t c = s & C;
    const uint8_t a8 = static_cast<uint8_t>(a);
    const uint8_t b8 = static_cast<uint8_t>(b);

    const uint8_t a0 = a8 & 0x01u;
    const uint8_t a3 = (a8 >> 3u) & 0x01u;
    const uint8_t b3 = (b8 >> 3u) & 0x01u;
    const uint8_t a7 = (a8 >> 7u) & 0x01u;
    const uint8_t b7 = (b8 >> 7u) & 0x01u;

    uint16_t result = 0;

    switch (cmd) {
        case ALU_ADD: {
            uint8_t r = static_cast<uint8_t>(a8 + b8);
            uint8_t r3 = (r >> 3u) & 0x01u;
            uint8_t r7 = (r >> 7u) & 0x01u;
            uint8_t Hf = (a3 & b3) | (b3 & (r3 ^ 1u)) | ((r3 ^ 1u) & a3);
            uint8_t Vf = (a7 & b7 & (r7 ^ 1u)) | ((a7 ^ 1u) & (b7 ^ 1u) & r7);
            uint8_t Nf = r7;
            uint8_t Zf = (r == 0u) ? 1u : 0u;
            uint8_t Cf = (a7 & b7) | (b7 & (r7 ^ 1u)) | ((r7 ^ 1u) & a7);
            uint8_t Sf = Nf ^ Vf;
            SET_BIT(s, SREG_H_I, Hf);
            SET_BIT(s, SREG_S_I, Sf);
            SET_BIT(s, SREG_V_I, Vf);
            SET_BIT(s, SREG_N_I, Nf);
            SET_BIT(s, SREG_Z_I, Zf);
            SET_BIT(s, SREG_C_I, Cf);
            result = r;
            break;
        }
        case ALU_ADDW: {
            uint16_t r = static_cast<uint16_t>(a + b);
            uint8_t a15 = (a >> 15u) & 0x01u;
            uint8_t r15 = (r >> 15u) & 0x01u;
            uint8_t Vf = (a15 ^ 1u) & r15;
            uint8_t Nf = r15;
            uint8_t Zf = (r == 0u) ? 1u : 0u;
            uint8_t Cf = (r15 ^ 1u) & a15;
            uint8_t Sf = Nf ^ Vf;
            SET_BIT(s, SREG_S_I, Sf);
            SET_BIT(s, SREG_V_I, Vf);
            SET_BIT(s, SREG_N_I, Nf);
            SET_BIT(s, SREG_Z_I, Zf);
            SET_BIT(s, SREG_C_I, Cf);
            result = r;
            break;
        }
        case ALU_ADC: {
            uint8_t r = static_cast<uint8_t>(a8 + b8 + c);
            uint8_t r3 = (r >> 3u) & 0x01u;
            uint8_t r7 = (r >> 7u) & 0x01u;
            uint8_t Hf = (a3 & b3) | (b3 & (r3 ^ 1u)) | ((r3 ^ 1u) & a3);
            uint8_t Vf = (a7 & b7 & (r7 ^ 1u)) | ((a7 ^ 1u) & (b7 ^ 1u) & r7);
            uint8_t Nf = r7;
            uint8_t Zf = (r == 0u) ? 1u : 0u;
            uint8_t Cf = (a7 & b7) | (b7 & (r7 ^ 1u)) | ((r7 ^ 1u) & a7);
            uint8_t Sf = Nf ^ Vf;
            SET_BIT(s, SREG_H_I, Hf);
            SET_BIT(s, SREG_S_I, Sf);
            SET_BIT(s, SREG_V_I, Vf);
            SET_BIT(s, SREG_N_I, Nf);
            SET_BIT(s, SREG_Z_I, Zf);
            SET_BIT(s, SREG_C_I, Cf);
            result = r;
            break;
        }
        case ALU_SUB:
        case ALU_CP: {
            uint8_t r = static_cast<uint8_t>(a8 - b8);
            uint8_t r3 = (r >> 3u) & 0x01u;
            uint8_t r7 = (r >> 7u) & 0x01u;
            uint8_t Hf = ((a3 ^ 1u) & b3) | (b3 & r3) | (r3 & (a3 ^ 1u));
            uint8_t Vf = (a7 & (b7 ^ 1u) & (r7 ^ 1u)) | ((a7 ^ 1u) & b7 & r7);
            uint8_t Nf = r7;
            uint8_t Zf = (r == 0u) ? 1u : 0u;
            uint8_t Cf = ((a7 ^ 1u) & b7) | (b7 & r7) | (r7 & (a7 ^ 1u));
            uint8_t Sf = Nf ^ Vf;
            SET_BIT(s, SREG_H_I, Hf);
            SET_BIT(s, SREG_S_I, Sf);
            SET_BIT(s, SREG_V_I, Vf);
            SET_BIT(s, SREG_N_I, Nf);
            SET_BIT(s, SREG_Z_I, Zf);
            SET_BIT(s, SREG_C_I, Cf);
            result = r;
            break;
        }
        case ALU_SUBW: {
            uint16_t r = static_cast<uint16_t>(a - b);
            uint8_t a15 = (a >> 15u) & 0x01u;
            uint8_t r15 = (r >> 15u) & 0x01u;
            uint8_t Vf = a15 & (r15 ^ 1u);
            uint8_t Nf = r15;
            uint8_t Zf = (r == 0u) ? 1u : 0u;
            uint8_t Cf = r15 & (a15 ^ 1u);
            uint8_t Sf = Nf ^ Vf;
            SET_BIT(s, SREG_S_I, Sf);
            SET_BIT(s, SREG_V_I, Vf);
            SET_BIT(s, SREG_N_I, Nf);
            SET_BIT(s, SREG_Z_I, Zf);
            SET_BIT(s, SREG_C_I, Cf);
            result = r;
            break;
        }
        case ALU_SBC:
        case ALU_SBCI:
        case ALU_CPC: {
            uint8_t r = static_cast<uint8_t>(a8 - b8 - c);
            uint8_t r3 = (r >> 3u) & 0x01u;
            uint8_t r7 = (r >> 7u) & 0x01u;
            uint8_t Hf = ((a3 ^ 1u) & b3) | (b3 & r3) | (r3 & (a3 ^ 1u));
            uint8_t Vf = (a7 & (b7 ^ 1u) & (r7 ^ 1u)) | ((a7 ^ 1u) & b7 & r7);
            uint8_t Nf = r7;
            // AVR spec: SBC/SBCI/CPC Z flag is sticky (stays set only if previously set AND result == 0)
            uint8_t Zf = ((r == 0u) && ((s & Z) != 0u)) ? 1u : 0u;
            uint8_t Cf = ((a7 ^ 1u) & b7) | (b7 & r7) | (r7 & (a7 ^ 1u));
            uint8_t Sf = Nf ^ Vf;
            SET_BIT(s, SREG_H_I, Hf);
            SET_BIT(s, SREG_S_I, Sf);
            SET_BIT(s, SREG_V_I, Vf);
            SET_BIT(s, SREG_N_I, Nf);
            SET_BIT(s, SREG_Z_I, Zf);
            SET_BIT(s, SREG_C_I, Cf);
            result = r;
            break;
        }
        case ALU_MUL: {
            uint16_t r = static_cast<uint16_t>(static_cast<uint16_t>(a8) * static_cast<uint16_t>(b8));
            uint8_t Cf = (r >> 15u) & 0x01u;
            uint8_t Zf = (r == 0x0000u) ? 1u : 0u;
            SET_BIT(s, SREG_Z_I, Zf);
            SET_BIT(s, SREG_C_I, Cf);
            result = r;
            break;
        }
        case ALU_INC: {
            uint8_t r = static_cast<uint8_t>(a8 + 1u);
            uint8_t Nf = (r >> 7u) & 0x01u;
            uint8_t Zf = (r == 0u) ? 1u : 0u;
            uint8_t Vf = (a8 == 0x7Fu) ? 1u : 0u;
            uint8_t Sf = Nf ^ Vf;
            SET_BIT(s, SREG_S_I, Sf);
            SET_BIT(s, SREG_V_I, Vf);
            SET_BIT(s, SREG_N_I, Nf);
            SET_BIT(s, SREG_Z_I, Zf);
            result = r;
            break;
        }
        case ALU_DEC: {
            uint8_t r = static_cast<uint8_t>(a8 - 1u);
            uint8_t Nf = (r >> 7u) & 0x01u;
            uint8_t Zf = (r == 0u) ? 1u : 0u;
            uint8_t Vf = (a8 == 0x80u) ? 1u : 0u;
            uint8_t Sf = Nf ^ Vf;
            SET_BIT(s, SREG_S_I, Sf);
            SET_BIT(s, SREG_V_I, Vf);
            SET_BIT(s, SREG_N_I, Nf);
            SET_BIT(s, SREG_Z_I, Zf);
            result = r;
            break;
        }
        case ALU_ASR: {
            uint8_t r = static_cast<uint8_t>((a8 >> 1u) | (a8 & 0x80u));
            uint8_t Cf = a0;
            uint8_t Nf = (r >> 7u) & 0x01u;
            uint8_t Zf = (r == 0u) ? 1u : 0u;
            uint8_t Vf = Nf ^ Cf;
            uint8_t Sf = Nf ^ Vf;
            SET_BIT(s, SREG_S_I, Sf);
            SET_BIT(s, SREG_V_I, Vf);
            SET_BIT(s, SREG_N_I, Nf);
            SET_BIT(s, SREG_Z_I, Zf);
            SET_BIT(s, SREG_C_I, Cf);
            result = r;
            break;
        }
        case ALU_AND: {
            uint8_t r = static_cast<uint8_t>(a8 & b8);
            uint8_t Vf = 0u;
            uint8_t Nf = (r >> 7u) & 0x01u;
            uint8_t Zf = (r == 0u) ? 1u : 0u;
            uint8_t Sf = Nf ^ Vf;
            SET_BIT(s, SREG_S_I, Sf);
            SET_BIT(s, SREG_V_I, Vf);
            SET_BIT(s, SREG_N_I, Nf);
            SET_BIT(s, SREG_Z_I, Zf);
            result = r;
            break;
        }
        case ALU_EOR: {
            uint8_t r = static_cast<uint8_t>(a8 ^ b8);
            uint8_t Vf = 0u;
            uint8_t Nf = (r >> 7u) & 0x01u;
            uint8_t Zf = (r == 0u) ? 1u : 0u;
            uint8_t Sf = Nf ^ Vf;
            SET_BIT(s, SREG_S_I, Sf);
            SET_BIT(s, SREG_V_I, Vf);
            SET_BIT(s, SREG_N_I, Nf);
            SET_BIT(s, SREG_Z_I, Zf);
            result = r;
            break;
        }
        case ALU_OR: {
            uint8_t r = static_cast<uint8_t>(a8 | b8);
            uint8_t Vf = 0u;
            uint8_t Nf = (r >> 7u) & 0x01u;
            uint8_t Zf = (r == 0u) ? 1u : 0u;
            uint8_t Sf = Nf ^ Vf;
            SET_BIT(s, SREG_S_I, Sf);
            SET_BIT(s, SREG_V_I, Vf);
            SET_BIT(s, SREG_N_I, Nf);
            SET_BIT(s, SREG_Z_I, Zf);
            result = r;
            break;
        }
        case ALU_LSL: {
            uint8_t r = static_cast<uint8_t>(a8 << 1u);
            uint8_t Hf = a3;
            uint8_t Cf = a7;
            uint8_t Nf = (r >> 7u) & 0x01u;
            uint8_t Zf = (r == 0u) ? 1u : 0u;
            uint8_t Vf = Nf ^ Cf;
            uint8_t Sf = Nf ^ Vf;
            SET_BIT(s, SREG_H_I, Hf);
            SET_BIT(s, SREG_S_I, Sf);
            SET_BIT(s, SREG_V_I, Vf);
            SET_BIT(s, SREG_N_I, Nf);
            SET_BIT(s, SREG_Z_I, Zf);
            SET_BIT(s, SREG_C_I, Cf);
            result = r;
            break;
        }
        case ALU_LSR: {
            uint8_t r = static_cast<uint8_t>(a8 >> 1u);
            uint8_t Cf = a0;
            uint8_t Nf = 0u;
            uint8_t Zf = (r == 0u) ? 1u : 0u;
            uint8_t Vf = Nf ^ Cf;
            uint8_t Sf = Nf ^ Vf;
            SET_BIT(s, SREG_S_I, Sf);
            SET_BIT(s, SREG_V_I, Vf);
            SET_BIT(s, SREG_N_I, Nf);
            SET_BIT(s, SREG_Z_I, Zf);
            SET_BIT(s, SREG_C_I, Cf);
            result = r;
            break;
        }
        case ALU_NEG: {
            uint8_t r = static_cast<uint8_t>(0x00u - a8);
            uint8_t r3 = (r >> 3u) & 0x01u;
            uint8_t r7 = (r >> 7u) & 0x01u;
            uint8_t Hf = r3 | a3;
            uint8_t Vf = (r == 0x80u) ? 1u : 0u;
            uint8_t Nf = r7;
            uint8_t Zf = (r == 0u) ? 1u : 0u;
            uint8_t Cf = (r != 0u) ? 1u : 0u;
            uint8_t Sf = Nf ^ Vf;
            SET_BIT(s, SREG_H_I, Hf);
            SET_BIT(s, SREG_S_I, Sf);
            SET_BIT(s, SREG_V_I, Vf);
            SET_BIT(s, SREG_N_I, Nf);
            SET_BIT(s, SREG_Z_I, Zf);
            SET_BIT(s, SREG_C_I, Cf);
            result = r;
            break;
        }
        case ALU_COM: {
            uint8_t r = static_cast<uint8_t>(0xFFu - a8);
            uint8_t Vf = 0u;
            uint8_t Nf = (r >> 7u) & 0x01u;
            uint8_t Zf = (r == 0u) ? 1u : 0u;
            uint8_t Cf = 1u;
            uint8_t Sf = Nf ^ Vf;
            SET_BIT(s, SREG_S_I, Sf);
            SET_BIT(s, SREG_V_I, Vf);
            SET_BIT(s, SREG_N_I, Nf);
            SET_BIT(s, SREG_Z_I, Zf);
            SET_BIT(s, SREG_C_I, Cf);
            result = r;
            break;
        }
        case ALU_ROL: {
            uint8_t r = static_cast<uint8_t>((a8 << 1u) | c);
            uint8_t Hf = a3;
            uint8_t Cf = a7;
            uint8_t Nf = (r >> 7u) & 0x01u;
            uint8_t Zf = (r == 0u) ? 1u : 0u;
            uint8_t Vf = Nf ^ Cf;
            uint8_t Sf = Nf ^ Vf;
            SET_BIT(s, SREG_H_I, Hf);
            SET_BIT(s, SREG_S_I, Sf);
            SET_BIT(s, SREG_V_I, Vf);
            SET_BIT(s, SREG_N_I, Nf);
            SET_BIT(s, SREG_Z_I, Zf);
            SET_BIT(s, SREG_C_I, Cf);
            result = r;
            break;
        }
        case ALU_ROR: {
            uint8_t r = static_cast<uint8_t>((a8 >> 1u) | (c << 7u));
            uint8_t Cf = a0;
            uint8_t Nf = (r >> 7u) & 0x01u;
            uint8_t Zf = (r == 0u) ? 1u : 0u;
            uint8_t Vf = Nf ^ Cf;
            uint8_t Sf = Nf ^ Vf;
            SET_BIT(s, SREG_S_I, Sf);
            SET_BIT(s, SREG_V_I, Vf);
            SET_BIT(s, SREG_N_I, Nf);
            SET_BIT(s, SREG_Z_I, Zf);
            SET_BIT(s, SREG_C_I, Cf);
            result = r;
            break;
        }
        default:
            assert(false && "Unknown ALU command");
            break;
    }

    *sreg = s;
    return result;
}

void vcpu::alu(uint16_t a, uint16_t b, uint8_t *sreg,
               uint16_t (&res)[ALU_CMDS], uint16_t (&sreg_res)[ALU_CMDS]) {
    for (int cmd = 0; cmd < ALU_CMDS; ++cmd) {
        uint8_t tmp_sreg = *sreg;
        res[cmd] = alu(cmd, a, b, &tmp_sreg);
        sreg_res[cmd] = tmp_sreg;
    }
}

///
/// Utils
///

void vcpu::swap_bytes(uint16_t &val) {
    val = (val >> 8u) | (val << 8u);
}

///
/// OPs
///


/***
 * RJMP – Relative Jump
 * Operation: PC <- PC + k + 1
 * @param inst
 * Opcode: 1100 kkkk kkkk kkkk
 */

void vcpu::rjmp(uint16_t inst) {
    int16_t k = sign_extend_12(inst);
    cpu_state.pc = static_cast<uint16_t>(cpu_state.pc + k);

    DEBUG_PRINT("\t rjmp \t.%i", static_cast<int>(k) * 2);
}
/**
 * JMP - Jump
 * Operation: PC <- k
 * @param inst
 * Opcode:  1001 010k kkkk 110k
 *          kkkk kkkk kkkk kkkk
 *
 * CALL - Long Call to a Subroutine
 * @param inst
 * Opcode:  1001 010k kkkk 111k
            kkkk kkkk kkkk kkkk
 */

void vcpu::jmp_call(uint16_t inst) {
    uint16_t addr = fetch_app(static_cast<uint16_t>(cpu_state.pc + 1u)) & 0x3FFFu;
    if (inst & 0x2u) {
        uint16_t ret_addr = (cpu_state.pc + 2u) & 0x3FFFu;
        uint16_t sp = get_sp();
        // AVR stack pushes return address big-endian: low byte at SP, high byte at SP-1
        store_to_data(sp, static_cast<uint8_t>(ret_addr & 0xFFu));
        store_to_data(static_cast<uint16_t>(sp - 1u), static_cast<uint8_t>((ret_addr >> 8u) & 0xFFu));
        set_sp(static_cast<uint16_t>(sp - 2u));

        cpu_state.pc = addr;
        DEBUG_PRINT("\t call \t 0x%04x; \t (%i) <- 0x%02x", addr << 1, sp - 1, ret_addr << 1);
    } else {
        cpu_state.pc = addr;
        DEBUG_PRINT("\t jmp \t 0x%04x", addr << 1);
    }
}

/**
 * RCALL – Relative Call to Subroutine
 * @param inst
 * Opcode: 1101 kkkk kkkk kkkk
 *
 */

void vcpu::rcall(uint16_t inst) {
    int16_t k = sign_extend_12(inst);
    uint16_t ret_addr = (cpu_state.pc + 1u) & 0x3FFFu;

    uint16_t sp = get_sp();
    store_to_data(sp, static_cast<uint8_t>(ret_addr & 0xFFu));
    store_to_data(static_cast<uint16_t>(sp - 1u), static_cast<uint8_t>((ret_addr >> 8u) & 0xFFu));
    set_sp(static_cast<uint16_t>(sp - 2u));

    cpu_state.pc = static_cast<uint16_t>(cpu_state.pc + k);
    DEBUG_PRINT("\t rcall \t.%i", k);
}

/**
 * Returns from subroutine. The return address is loaded from the STACK.
 * The Stack Pointer uses a preincrement scheme during RET.
 * @param inst
 * Opcode: 1001 0101 0000 1000
 */

void vcpu::ret(uint16_t inst) {
    (void) inst;
    uint16_t sp = static_cast<uint16_t>(get_sp() + 2u);
    set_sp(sp);

    uint16_t hi = load_from_data(static_cast<uint16_t>(sp - 1u));
    uint16_t lo = load_from_data(sp);

    cpu_state.pc = static_cast<uint16_t>(((hi << 8u) | lo) & 0x3FFFu);

    DEBUG_PRINT("\t ret \t");
    DEBUG_PRINT("");
}


/**
 *  IN/OUT
 *  OUT: Stores data from register Rr in the Register File to I/O Space
 * (Ports, Timers, Configuration Registers, etc.).
 * IN: Loads data from the I/O Space
 * (Ports, Timers, Configuration Registers, etc.) into
 * register Rd in the Register
 *
 * Opcode IN:   1011 0AAd dddd AAAA
 * Opcode OUT:  1011 1AAr rrrr AAAA
 *
 * IN:  Rd      <-- I/O(A)
 * OUT: I/O(A)  <-- Rr
 * @param inst
 */

void vcpu::in_out(uint16_t inst) {

    uint16_t A = IN_OUT_IMMEDIATE(inst);
    uint8_t rd = (inst >> 4u) & 0x1Fu;
    uint8_t val;

    bool out = (inst & 0x800u);
    if (out) { //OUT
        val = load_from_reg(rd);
        store_to_io(A, val);
        DEBUG_PRINT("\t out \t0x%02x, r%i; (A):0x%02x", A, rd, val);
    } else { //IN
        val = load_from_io(A);

        store_to_reg(rd, val); //no offset
        DEBUG_PRINT("\t in \tr%i, 0x%02x; (A):0x%02x", rd, A, val);
    }
}

/**
 * Performs the logical EOR between the contents of register Rd and register Rr
 * and places the result in the destination register Rd.
 * @param inst
 * Opcode: 0010 01rd dddd rrrr
 * Rd <- Rd ^ Rr
 */

void vcpu::eor(uint16_t inst) {
    uint16_t r = ARITH_RADDR(inst);
    uint16_t d = (inst >> 4u) & 0x1fu;

    uint16_t val_r = load_from_reg(r);
    uint16_t val_d = load_from_reg(d);

    uint8_t res = alu(ALU_EOR, val_d, val_r, cpu_state.sreg);

    store_to_reg(d, res);

    DEBUG_PRINT("\t eor \tr%i, r%i; (0x%02x ^ 0x%02x = 0x%02x)", d, r, val_d, val_r, res);
}

/**
 * Loads an 8 bit constant directly to register 16 to 31.
 * @param inst
 * Opcode: 1110 KKKK dddd KKKK
 * Rd <- K
 */

void vcpu::ldi(uint16_t inst) {
    uint16_t K1 = inst & 0xfu;
    uint16_t K2 = (inst >> 4u) & 0xF0u;
    uint16_t K = K1 | K2;
    uint16_t d = ((inst >> 4u) & 0xFu) + 16u;
    store_to_reg(d, K);

    DEBUG_PRINT("\t ldi \tr%i, 0x%02x;", d, K);
}

/**
 * LDD – Load Indirect from Data Space to Register using Index Y/Z without Post/Pre decrement.
 * Operations:
 *  Rd <- (Y)
 *  Rd <- (Y+q)
 * @param inst
 *
 * (iv) 10q0 qq0d dddd 1qqq Y
 * (i)  1000 000d dddd 1000 Y
 *
 * (iv) 10q0 qq0d dddd 0qqq Z
 * (i)  1000 000d dddd 0000 Z
 *
 * 0x8981
 *      1000 1001 1000 0001
 */

void vcpu::ldd_4(uint16_t inst) {
    uint16_t d = inst >> 4u & 0x1fu;
    uint8_t isY = (inst & 0x8u) >> 2u;

    uint16_t indx = ZL - isY;
    uint16_t addr_YZ = load_from_reg16(indx);

    uint8_t val_YZ;
#ifdef ATMEGAVM_TRACE
    char type = (isY) ? 'Y' : 'Z';
#endif

    uint8_t q = (inst & 0x07u) | ((inst & 0xC00u) >> 7u) | ((inst & 0x2000u) >> 8u);
    val_YZ = load_from_data(addr_YZ + q);

    store_to_reg(d, val_YZ);

    DEBUG_PRINT("\t ldd \tr%i, %c+%i; \tr%i <- %i (0x%04x)", d, type, q, d, val_YZ, addr_YZ + q);
}

/**
 * LDD – Load Indirect from Data Space to Register using Index Y/Z/X
 * @param inst
 *                          .-- if 0: Y
 * (ii)     1001 000d dddd 1001     Rd <- (Y/Z); Y++
 * (iii)    1001 000d dddd 1010     Y--; Rd <- (Y/Z)
 *
 */

void vcpu::ldz_lds(uint16_t inst) {
    if((inst & 0xfu) == 0x00) {
        lds(inst);
        return;
    }

    uint16_t d = (inst >> 4u) & 0x1fu;

    uint16_t addr_Z = ZL;
    uint16_t Z = load_from_reg16(addr_Z);

    uint8_t val8_Z;
#ifdef ATMEGAVM_TRACE
    char type = 'Z';
#endif

    if (inst & 0x01u) {
        //Rd <- (Z)
        val8_Z = load_from_data(Z);
        store_to_reg(d, val8_Z);

        //post inc:
        Z++;
        store_to_reg16(addr_Z, Z);
        DEBUG_PRINT("\t ld \tr%i, %c+; %c:0x%02x (%c):0x%02x", d, type, type, Z, type, val8_Z);
    } else {
        //(iii) pre dec:
        Z--;
        store_to_reg16(addr_Z, Z);

        //Rd <- (Z)
        val8_Z = load_from_data(Z);
        store_to_reg(d, val8_Z);
        DEBUG_PRINT("\t ld \tr%i, -%c; %c:0x%02x (%c):0x%02x", d, type, type, Z, type, val8_Z);
    }
}

/**
 * LDY
 * @param inst
 */

void vcpu::ldy(uint16_t inst) {
    uint16_t d = (inst >> 4u) & 0x1fu;

    uint16_t addr_y = YL;

    uint16_t Y = load_from_reg16(addr_y);

    uint8_t val8_Y;
#ifdef ATMEGAVM_TRACE
    char type = 'Y';
#endif

    if (inst & 0x01u) {
        //Rd <- (Y)
        val8_Y = load_from_data(Y);
        store_to_reg(d, val8_Y);

        //post inc:
        Y++;
        store_to_reg16(addr_y, Y);
        DEBUG_PRINT("\t ld \tr%i, %c+; %c:0x%02x (%c):0x%02x", d, type, type, Y, type, val8_Y);
    } else {
        //Pre Dec
        Y--;
        store_to_reg16(addr_y, Y);
        //Rd <- (Y)
        val8_Y = load_from_data(Y);
        store_to_reg(d, val8_Y);
        DEBUG_PRINT("\t ld \tr%i, -%c; %c:0x%02x (%c):0x%02x", d, type, type, Y, type, val8_Y);
    }
}

/**
 * Load Program Memory
 * (i)      Operation R0 <-- (Z)
 * (ii)     Operation Rd <-- (Z)
 * (iii)    Operation Rd <-- (Z), Z <-- Z + 1
 *
 * @param inst
 * (i)      1001 0101 1100 1000
 * (ii)     1001 000d dddd 0100
 * (iii)    1001 000d dddd 0101
 *
 */

void vcpu::lpm(uint16_t inst) {
    uint8_t d = (inst >> 4u) & 0x1fu;
    uint16_t Z_1 = load_from_reg16(ZL);

    bool ungerade = Z_1 & 0x1u;
    uint16_t Z = Z_1 >> 1u;

    uint16_t val = fetch_app(Z);

    if (ungerade) {
        swap_bytes(val);
    }

    uint8_t val8 = val;

    uint16_t lpm_t = inst & 0xF;
    if (lpm_t == 0x8u) {
        store_to_reg(R0, val8);
        DEBUG_PRINT("\t lpm \tr%i, Z; \t(Z):0x%04x, ['%c']", d, Z_1, val8);
    } else if (lpm_t == 0x4u) {

        store_to_reg(d, val8);
        DEBUG_PRINT("\t lpm \tr%i, Z; \t(Z):0x%04x, ['%c']", d, Z_1, val8);
    } else if (lpm_t == 0x5u) {
        store_to_reg(d, val8);
        Z_1++; //post increment
        store_to_reg16(ZL, Z_1);
        DEBUG_PRINT("\t lpm \tr%i, Z+; \t(Z):0x%04x, ['%c']", d, Z_1, val8);
    }
}

/**
 * LDS – Load Direct from Data Space
 * @param inst
 * 1001 000d dddd 0000
 * kkkk kkkk kkkk kkkk
 */

void vcpu::lds(uint16_t inst) {
    uint16_t d = (inst >> 4u) & 0x1fu;
    cpu_state.pc = (cpu_state.pc + 1u) & 0x3FFFu;
    uint16_t k = fetch_app(cpu_state.pc);

    uint16_t W = load_from_data(k);

    store_to_reg(d, W);
    DEBUG_PRINT("\t lds \tr%i, 0x%04x; \t (k):0x%04x; \t", d, k, W);
}

/**
 * POP/PUSH
 * @param inst
 * POP:     1001 000d dddd 1111
 * PUSH:    1001 001d dddd 1111
 */

void vcpu::pop_push(uint16_t inst) {
    if (inst & 0x200) { //PUSH
        push(inst);
    } else { //POP
        pop(inst);
    }
}

/**
 *  Pop Register from Stack
 *  This instruction loads register Rd with a byte from the STACK.
 *  The Stack Pointer is pre-incremented by 1 before
 *  the POP.
 * @param inst
 * Opcode: 1001 000d dddd 1111
 */

void vcpu::pop(uint16_t inst) {
    uint16_t d = (inst >> 4u) & 0x1fu;
    uint16_t sp = static_cast<uint16_t>(get_sp() + 1u);
    set_sp(sp);

    uint8_t val = load_from_data(sp);
    store_to_reg(d, val);

    DEBUG_PRINT("\t pop \tr%i; \t 0x%02x", d, val);
}

/**
 * This instruction stores the contents of register Rr on the STACK.
 * The Stack Pointer is post-decremented by 1 after the PUSH.
 * @param inst
 * Opcode: 1001 001d dddd 1111
 */

void vcpu::push(uint16_t inst) {
    uint16_t d = (inst >> 4u) & 0x1fu;
    uint8_t val = load_from_reg(d);
    uint16_t sp = get_sp();
    store_to_data(sp, val);

    set_sp(static_cast<uint16_t>(sp - 1u));
    DEBUG_PRINT("\t push \tr%i; \t 0x%02x", d, val);
}

/**
 * Store Indirect From Register to Data Space using Index X (*X)
 *  (i)      Operation (X) <-- Rr
 *  (ii)     Operation (X) <-- Rr     X  <-- X+1
 *  (iii)    Operation X <-- X -1    (X) <-- Rr
 *
 *  (i)   1001 001r rrrr 1100
 *  (ii)  1001 001r rrrr 1101
 *  (iii) 1001 001r rrrr 1110
 *
 *  @param inst
 *
 */

void vcpu::st(uint16_t inst) {
    uint16_t r = (inst >> 4u) & 0x1fu;
    uint8_t Rr = load_from_reg(r);


    uint16_t addr = load_from_reg16(XL);
    uint16_t st_v = (inst & 0x3u);

    switch (st_v) {
        case 0u: ///(i) normal
            store_to_data(addr, Rr);
            DEBUG_PRINT("\t st \tX, r%i; \t(0x%04x) <- 0x%02x", r, addr, Rr);
            break;
        case 1u: ///(ii) Post Inc
            store_to_data(addr, Rr);
            DEBUG_PRINT("\t st \tX+, r%i; \t(0x%04x) <- 0x%02x", r, addr, Rr);

            addr++;
            store_to_reg16(XL, addr);
            break;
        case 2u: ///(iii) Pre Dec
            addr--;
            store_to_reg16(XL, addr);

            store_to_data(addr, Rr);
            DEBUG_PRINT("\t st \t-X, r%i; \t(0x%04x) <- 0x%02x", r, addr, Rr);
            break;
    }
}

/**
 * STD
 * @param inst
 * (iv)     (Y+q)   <-- Rr
 * (i)      (Y)     <-- Rr
 *
 * (i)      ST Y, Rr       OPC: 1000 001r rrrr 1000
 * (iv)     STD Y+q, Rr    OPC: 10q0 qq1r rrrr 1qqq
 *
 * (i)                          1000 001r rrrr 0000
 * (iv)                         10q0 qq1r rrrr 0qqq
 *
 *                       MASK: 1101 0010 0000 0000
 *                       MASK: 0xD200
 *                       OPC:  0x8200
 */

void vcpu::std_4(uint16_t inst) {
    uint16_t r = (inst >> 4u) & 0x1fu;

    uint8_t isY = (inst & 0x8u) >> 2u;
    uint16_t indx = ZL - isY; //changed to YL if isY

    uint16_t addr_YZ = load_from_reg16(indx);
    uint8_t rv = load_from_reg(r);

#ifdef ATMEGAVM_TRACE
    char type = (isY) ? 'Y' : 'Z';
#endif

    uint8_t q = (inst & 0x07u) | ((inst & 0xC00u) >> 7u) | ((inst & 0x2000u) >> 8u);

    uint16_t rel_addr = addr_YZ + q;

    store_to_data(rel_addr, rv);
    DEBUG_PRINT("\t std \t%c+%i, r%i;\t 0x%04x <- 0x%02x", type, q, r, rel_addr, rv);
}

/**
 * STD Store Indirect from Register to Data Space using Index Y/Z
 *
 * (ii)     (Y)     <-- Rr
 * (iii)    (Y)     <-- Y - 1
 *
 * (ii)     ST Y+, Rr      OPC: 1001 001r rrrr 1001
 * (iii)    ST -Y, Rr      OPC: 1001 001r rrrr 1010
 *
 * (ii)                         1001 001r rrrr 0001
 * (iii)                        1001 001r rrrr 0010
 *
 *                         MASK:1111 1110 0000 0100
 *
 */

void vcpu::std_sts(uint16_t inst) {
    if(!(inst & 0x000Fu)) {
        sts(inst);
        return;
    }
    uint16_t r = (inst >> 4u) & 0x1fu;

    uint8_t isY = (inst & 0x8u) >> 2u;
    uint16_t addr_YZ = ZL - isY; //changed to YL if isY

    uint16_t addr = load_from_reg16(addr_YZ);
    uint8_t rv = load_from_reg(r);

    // Bit 0 distinguishes post-increment (xxx1: Y+/Z+) from pre-decrement (xx10: -Y/-Z)
    bool post_inc = (inst & 0x01u) != 0u;

#ifdef ATMEGAVM_TRACE
    char type = (isY) ? 'Y' : 'Z';
#endif

    if (post_inc) { //(ii) POST INCREMENT
        store_to_data(addr, rv);

        addr++;
        store_to_reg16(addr_YZ, addr);
        DEBUG_PRINT("\t st \t %c+, r%i;\t(%c):0x%02x", type, r, type, addr);
    } else { //(iii) PRE DECREMENT
        addr--;
        store_to_reg16(addr_YZ, addr);

        store_to_data(addr, rv);
        DEBUG_PRINT("\t st \t -%c, r%i;\t(%c):0x%02x", type, r, type, addr);
    }

}

/**
 * STS – Store Direct to Data Space
 *  1001 001d dddd 0000
 *  kkkk kkkk kkkk kkkk
 */

void vcpu::sts(uint16_t inst) {
    uint16_t d = (inst >> 4u) & 0x1fu;
    cpu_state.pc = (cpu_state.pc + 1u) & 0x3FFFu;
    uint16_t k = fetch_app(cpu_state.pc);
    uint16_t D = load_from_reg(d);
    store_to_data(k, D);
    DEBUG_PRINT("\t sts \t0x%04x, r%i; \t (k):0x%04x; \t", k, d, D);

}

/**
 * CPI – Compare with Immediate
 * Res = Rd - K
 * @param inst
 * Opcode: 0011 KKKK dddd KKKK
 * Rd - K
 */

void vcpu::cpi(uint16_t inst) {

    uint16_t d = ((inst >> 4u) & 0xFu) + 16u;
    uint8_t Rd = load_from_reg(d);
    uint8_t K = (inst & 0xfu) | ((inst >> 4u) & 0xF0u);

    alu(ALU_CPI, Rd, K, cpu_state.sreg);
    DEBUG_PRINT("\t cpi \tr%i, 0x%02x", d, K);
}

/**
 * OR – Logical OR
 * @param inst
 * Opcode: 0010 10rd dddd rrrr
 * Rd <- Rd | K
 */

void vcpu::or_(uint16_t inst) {
    uint16_t r = ARITH_RADDR(inst);
    uint16_t d = (inst >> 4u) & 0x1fu;

    uint16_t R = load_from_reg(r);
    uint16_t D = load_from_reg(d);

    uint16_t res = alu(ALU_OR, D, R, cpu_state.sreg);

    store_to_reg(d, res);

    DEBUG_PRINT("\t or \t r%i, r%i", d, r);
}

/**
 * ORI – Logical OR with Immediate
 * 0110 KKKK dddd KKKK
 * 16 <= d <= 31, 0 <= K <= 255
 */
void vcpu::ori(uint16_t inst) {

    uint16_t d = ((inst >> 4u) & 0xfu) + 16u;

    uint16_t K = (inst & 0xfu) | ((inst >> 4u) & 0xf0u);
    uint16_t D = load_from_reg(d);

    uint16_t res = alu(ALU_OR, D, K, cpu_state.sreg);

    store_to_reg(d, res);

    DEBUG_PRINT("\t ori \t r%i, %i", d, K);
}

/**
 *
 * CPC - Compare with Carry
 * @param inst
 * Opcode: 0000 01rd dddd rrrr
 * Rd - Rr - C
 */

/**
 * CP – Compare
 * @param inst
 * Opcode: 0001 01rd dddd rrrr
 * Rd - Rr
 */

void vcpu::cp_cpc(uint16_t inst, int cmd) {
    uint16_t d = (inst >> 4u) & 0x1fu;
    uint16_t r = (inst & 0xfu) | ((inst >> 5u) & 0x10u);

    uint16_t Rr = load_from_reg(r);
    uint16_t Rd = load_from_reg(d);

    alu(cmd, Rd, Rr, cpu_state.sreg);

#ifdef ATMEGAVM_TRACE
    if (cmd == ALU_CP) {
        DEBUG_PRINT("\t cp \tr%i, r%i; Rd:0x%02x, Rr:0x%02x", d, r, Rd, Rr);
    } else if (cmd == ALU_CPC) {
        DEBUG_PRINT("\t cpc \tr%i, r%i; Rd:0x%02x, Rr:0x%02x", d, r, Rd, Rr);
    }
#endif
}

/**
 * CPSE - Compare Skip if Equal
 * @param inst
 * 0001 00rd dddd rrrr
 * If Rd = Rr then PC <-- PC + 2 (or 3) else PC <-- PC + 1
 */

void vcpu::cpse(uint16_t inst) {
    uint16_t d = (inst >> 4u) & 0x1fu;
    uint16_t r = (inst & 0xfu) | ((inst >> 5u) & 0x10u);

    uint16_t Rr = load_from_reg(r);
    uint16_t Rd = load_from_reg(d);

    if (Rd == Rr) {
        uint16_t next_inst = fetch_app(static_cast<uint16_t>(cpu_state.pc + 1u));
        cpu_state.pc = static_cast<uint16_t>(cpu_state.pc + (is_two_word_inst(next_inst) ? 2u : 1u));
    }

    DEBUG_PRINT("\t cpse \tr%i, r%i; Rd:0x%02x, Rr:0x%02x", d, r, Rd, Rr);
}

/**
 * AND – Logical AND
 * @param inst
 * Opcode: 0010 00rd dddd rrrr
 * Rd <- Rd & Rr
 */

void vcpu::and_(uint16_t inst) {
    uint16_t r = ARITH_RADDR(inst);
    uint16_t d = (inst >> 4u) & 0x1fu;

    uint16_t R = load_from_reg(r);
    uint16_t D = load_from_reg(d);

    uint16_t res = alu(ALU_AND, D, R, cpu_state.sreg);

    store_to_reg(d, res);

    DEBUG_PRINT("\t and \tr%i, r%i; (%i & %i = %i)", d, r, D, R, res);
}

/**
 * ANDI - Logical AND with Immediate
 * Rd <-- Rd & K
 * 0111 KKKK dddd KKKK
 *
 */

void vcpu::andi(uint16_t inst) {
    uint16_t d = ((inst >> 4u) & 0xfu) + 16u;
    uint16_t K = (inst & 0x0Fu) | ((inst >> 4u) & 0xF0u);

    uint16_t D = load_from_reg(d);

    uint16_t res = alu(ALU_AND, D, K, cpu_state.sreg);
    store_to_reg(d, static_cast<uint8_t>(res));

    DEBUG_PRINT("\t andi \tr%i, %i; (%i & %i = %i)", d, K, D, K, res);
}

/**
 * SBC – Subtract with Carry
 * @param inst
 * Opcode: 0000 10rd dddd rrrr
 * Rd <- Rd - Rr - C
 */

void vcpu::sbc(uint16_t inst) {

    uint16_t r = ARITH_RADDR(inst);
    uint16_t d = (inst >> 4u) & 0x1fu;

#ifdef ATMEGAVM_TRACE
    uint8_t c = ((*cpu_state.sreg) & C);
#endif

    uint8_t Rr = load_from_reg(r);
    uint8_t Rd = load_from_reg(d);

    uint8_t res = alu(ALU_SBC, Rd, Rr, cpu_state.sreg);
    store_to_reg(d, res);

    DEBUG_PRINT("\t sbc \tr%i, r%i; (%i+%i+%i = %i) \t ", d, r, Rd, Rr, c, res);

}

/**
 * LSR – Logical Shift Right
 * @param inst
 * Opcode: 1001 010d dddd 0110
 * 0 → b7 - - - - - - - - - - - - - - - - - - b0 → C
 */

void vcpu::lsr(uint16_t inst){

    uint16_t d = (inst >> 4u) & 0x1fu;

    uint8_t D = load_from_reg(d);
    uint16_t res = alu(ALU_LSR, D, 1, cpu_state.sreg);
    store_to_reg(d, res);
    DEBUG_PRINT("\t lsr r%i; \t (%i << 1 = %i)", d, D, res);
}

/**
 * MUL Multiply Unsigned
 * @param inst
 * Opcode: 1001 11rd dddd rrrr
 * R1:R0 <- Rd * Rr; (unsigned <- unsigned * unsigned)
 */

void vcpu::mul(uint16_t inst) {

    uint16_t r = ARITH_RADDR(inst);
    uint16_t d = (inst >> 4u) & 0x1fu;

    uint8_t R = load_from_reg(r);
    uint8_t D = load_from_reg(d);

    uint16_t res = alu(ALU_MUL, D, R, cpu_state.sreg);
    store_to_reg16(R0, res);

    DEBUG_PRINT("\t mul r%i, r%i; \t (%i*%i = %i)", d, r, D, R, res);
}

/**
 * ASR – Arithmetic Shift Right
 * @param inst
 * 1001 010d dddd 0101
 */

void vcpu::asr(uint16_t inst) {

    uint16_t d = (inst >> 4u) & 0x1fu;

    uint8_t D = load_from_reg(d);
    uint16_t res = alu(ALU_ASR, D, 1, cpu_state.sreg);
    store_to_reg(d, res);
    DEBUG_PRINT("\t asr r%i; \t (%i >> 1 = %i)", d, D, res);
}

/**
 * ROR – Rotate Right through Carry
 * @param inst
 * 1001 010d dddd 0111
 */

void vcpu::ror(uint16_t inst) {
    uint16_t d = (inst >> 4u) & 0x1fu;

    uint8_t D = load_from_reg(d);
    uint16_t res = alu(ALU_ROR, D, 0, cpu_state.sreg);
    store_to_reg(d, res);
    DEBUG_PRINT("\t ror r%i; \t (ror(%i) = %i)", d, D, res);
}


/**
 * MOV – Copy Register
 * @param inst
 * Opcode: 0010 11rd dddd rrrr
 * Rd <- Rr
 */

void vcpu::mov(uint16_t inst) {
    uint16_t r = ARITH_RADDR(inst);
    uint16_t d = (inst >> 4u) & 0x1fu;

    uint8_t R = load_from_reg(r);
    store_to_reg(d, R);

    DEBUG_PRINT("\t mov \tr%i, r%i; r%i <- (%i)", d, r, d, r);
}

/**
 * INC – Increment
 * @param inst
 * Opcode: 1001 010d dddd 0011
 * Rd <- Rd + 1
 */

void vcpu::inc(uint16_t inst) {
    uint16_t d = (inst >> 4u) & 0x1fu;
    uint16_t D = load_from_reg(d);

    uint8_t res = static_cast<uint8_t>(alu(ALU_INC, D, 0x00u, cpu_state.sreg));
    store_to_reg(d, res);

    DEBUG_PRINT("\t inc \tr%i; (%i+1 = %i)", d, D, res);
}

/**
 * DEC – Decrement
 * @param inst
 * Opcode: 1001 010d dddd 1010
 * Rd ← Rd - 1
 */

void vcpu::dec(uint16_t inst) {
    uint16_t d = (inst >> 4u) & 0x1fu;
    uint16_t D = load_from_reg(d);

    uint8_t res = static_cast<uint8_t>(alu(ALU_DEC, D, 0x00u, cpu_state.sreg));
    store_to_reg(d, res);

    DEBUG_PRINT("\t dec \tr%i; (%i-1 = %i)", d, D, res);
}

/**
 * COM – One’s Complement
 * @param inst
 * Opcode: 1001 010d dddd 0000
 * Rd <- 0xFF - Rd
 */

void vcpu::com(uint16_t inst) {
    uint16_t d = (inst >> 4u) & 0x1fu;
    uint8_t Rd = load_from_reg(d);
    uint8_t val = static_cast<uint8_t>(alu(ALU_COM, Rd, 0x00u, cpu_state.sreg));
    store_to_reg(d, val);
    DEBUG_PRINT("\t com r%i \t; 0xFF - 0x%02x = 0x%02x", d, Rd, val);
}

/**
 * NEG – Two’s Complement
 * @param inst
 * Opcode: 1001 010d dddd 0001
 * Rd <-- $00 - Rd
 */

void vcpu::neg(uint16_t inst) {
    uint16_t d = (inst >> 4u) & 0x1fu;
    uint8_t Rd = load_from_reg(d);
    uint8_t val = static_cast<uint8_t>(alu(ALU_NEG, Rd, 0x00u, cpu_state.sreg));
    store_to_reg(d, val);

    DEBUG_PRINT("\t neg r%i \t", d);
}

/**
 * BRGE – Branch if Greater or Equal (Signed)
 * @param inst
 * Opcode: 1111 01kk kkkk k100
 * If(Rd >= Rr) { PC += k +1 } else { PC++ }
 */

void vcpu::brge(uint16_t inst) {
    int8_t k = sign_extend_7(inst >> 3u);

    // AVR spec: BRGE tests the Sign flag S directly (branches if S == 0)
    if ((*cpu_state.sreg & S) == 0u) {
        cpu_state.pc = static_cast<uint16_t>(cpu_state.pc + k);
    }
    DEBUG_PRINT("\t brge \t.%i", static_cast<int>(k) * 2);
}

/**
 * BRNE – Branch if Not Equal
 * Operation: If Rd != Rr (Z = 0) then PC <- PC + k + 1, else PC <- PC + 1
 * @param inst
 * Opcode: 1111 01kk kkkk k001
 * If(Rd != Rr) { PC += k + 1 } else { PC++ }
 */

void vcpu::brne(uint16_t inst) {
    int8_t k = sign_extend_7(inst >> 3u);

    bool zF = (*cpu_state.sreg & Z) != 0u;
    if (!zF) {
        //Tests the Zero Flag (Z) and branches relatively to PC if Z is cleared
        cpu_state.pc = static_cast<uint16_t>(cpu_state.pc + k);
    }
    DEBUG_PRINT("\t brne \t.%i", static_cast<int>(k) * 2);
}

/**
 * BREQ – Branch if Equal
 * @param inst
 * Opcode: 1111 00kk kkkk k001
 * If Rd = Rr (Z = 1) then PC ← PC + k + 1, else PC ← PC + 1
 */

void vcpu::breq(uint16_t inst) {
    int8_t k = sign_extend_7(inst >> 3u);

    bool zF = (*cpu_state.sreg & Z) != 0u;
    if (zF) { //Tests the Zero Flag (Z) and branches relatively to PC if Z is set.
        cpu_state.pc = static_cast<uint16_t>(cpu_state.pc + k);
    }
    DEBUG_PRINT("\t breq \t.%i", static_cast<int>(k) * 2);
}

/**
 * BRLT – Branch if Less Than (Signed)
 * @param inst
 * Opcode: 1111 00kk kkkk k100
 * If Rd < Rr (S = 1) then PC ← PC + k + 1, else PC ← PC + 1
 */

void vcpu::brlt(uint16_t inst) {
    int8_t k = sign_extend_7(inst >> 3u);

    // AVR spec: BRLT tests the Sign flag S directly (branches if S == 1)
    if ((*cpu_state.sreg & S) != 0u) {
        cpu_state.pc = static_cast<uint16_t>(cpu_state.pc + k);
    }
    DEBUG_PRINT("\t brlt \t.%i", static_cast<int>(k) * 2);
}

/**
 * BRCS – Branch if Carry Set
 * BRCC - Branch if Carry Cleared
 * @param inst
 * Opcode: 1111 00kk kkkk k000
 * If C = 1 then PC ← PC + k + 1, else PC ← PC + 1
 *
 * Opcode: 1111 01kk kkkk k000
 * If C = 0 then PC <- PC + k + 1, else PC <- PC + 1
 */

void vcpu::brcs_brcc(uint16_t inst) {
    int8_t k = sign_extend_7(inst >> 3u);

    bool carry_cleared = (inst & 0x400u) != 0u;
    bool cF = (*cpu_state.sreg & C) != 0u;

    bool t = cF ^ carry_cleared;

    if (t) { //Tests the Carry Flag (C) and branches relatively to PC if C is set
        cpu_state.pc = static_cast<uint16_t>(cpu_state.pc + k);
    }
#ifdef ATMEGAVM_TRACE
    if (carry_cleared) {
        DEBUG_PRINT("\t brcc \t.%i", static_cast<int>(k) * 2);
    } else {
        DEBUG_PRINT("\t brcs \t.%i", static_cast<int>(k) * 2);
    }
#endif
}

/**
 * BRPL – Branch if Plus
 * @param inst
 * opcode: 1111 01kk kkkk k010
 */

void vcpu::brpl(uint16_t inst) {
    int8_t k = sign_extend_7(inst >> 3u);

    bool nf = (*cpu_state.sreg & N) != 0u;

    if (!nf) { //Tests the Negative Flag (N) and branches relatively to PC if N is cleared
        cpu_state.pc = static_cast<uint16_t>(cpu_state.pc + k);
    }

    DEBUG_PRINT("\t brpl \t.%i", static_cast<int>(k) * 2);
}

/**
 * SBIC / SBIS – Skip if Bit in I/O Register is Cleared / Set
 * @param inst
 * SBIC OPCODE: 1001 1001 AAAA Abbb
 * SBIS OPCODE: 1001 1011 AAAA Abbb
 * If I/O(A,b) == sbis then PC <- PC + 2 (or 3) else PC <- PC + 1
 */

void vcpu::sbic_sbis(uint16_t inst) {
    bool sbis = ((inst >> 9u) & 0x1u) != 0u;
    uint8_t A = (inst >> 3u) & 0x1Fu;
    uint8_t b = inst & 0x7u;

    uint8_t R = load_from_io(A);
    bool bit_set = ((R >> b) & 0x1u) != 0u;

    if (bit_set == sbis) {
        uint16_t next_inst = fetch_app(static_cast<uint16_t>(cpu_state.pc + 1u));
        cpu_state.pc = static_cast<uint16_t>(cpu_state.pc + (is_two_word_inst(next_inst) ? 2u : 1u));
    }
    if (sbis) DEBUG_PRINT("\t sbis \t 0x%02x,%i", A, b);
    else DEBUG_PRINT("\t sbic \t 0x%02x,%i", A, b);
}

/**
 * SBRS – Skip if Bit in Register is Set
 * @param inst
 * OPCODE: 1111 111r rrrr 0bbb
 * If Rr(b) = 1 then PC <-- PC + 2 (or 3) else PC <-- PC + 1
 */

/**
 * SBRC – Skip if Bit in Register is Cleared
 * @param inst
 * OPCODE: 1111 110r rrrr 0bbb
 * If Rr(b) = 0 then PC <-- PC + 2 (or 3) else PC <-- PC + 1
 */

void vcpu::sbrs_sbrc(uint16_t inst) {
    bool sbrs = ((inst >> 9u) & 0x1u) != 0u;
    uint8_t r = (inst >> 4u) & 0x1Fu;
    uint8_t b = inst & 0x7u;

    uint8_t R = load_from_reg(r);
    bool bit_set = ((R >> b) & 0x1u) != 0u;

    if (bit_set == sbrs) {
        uint16_t next_inst = fetch_app(static_cast<uint16_t>(cpu_state.pc + 1u));
        cpu_state.pc = static_cast<uint16_t>(cpu_state.pc + (is_two_word_inst(next_inst) ? 2u : 1u));
    }
    if (sbrs) DEBUG_PRINT("\t sbrs \t r%i,%i", r, b);
    else DEBUG_PRINT("\t sbrc \t r%i,%i", r, b);
}

/**
 * CLI – Clear Global Interrupt Flag
 * @param inst
 * Opcode: 1001 0100 1111 1000
 * I ← 0
 */

void vcpu::cli(uint16_t inst) {
    (void) inst;
    SET_BIT(*cpu_state.sreg, SREG_I_I, 0u);
    DEBUG_PRINT("\t cli \t; SREG.I <- 0");
}

void vcpu::bset_bclr(uint16_t inst) {
    // BSET: 1001 0100 0sss 1000 (bit 7 == 0 -> set bit s)
    // BCLR: 1001 0100 1sss 1000 (bit 7 == 1 -> clear bit s)
    uint8_t s = static_cast<uint8_t>((inst >> 4u) & 0x7u);
    uint8_t val = (inst & 0x80u) ? 0u : 1u;
    uint8_t old_i = (*cpu_state.sreg >> SREG_I_I) & 1u;
    SET_BIT(*cpu_state.sreg, s, val);
    if (s == SREG_I_I && val == 1u && old_i == 0u) {
        irq_delay_ = true;
        request_jit_break();
    }
    DEBUG_PRINT("\t %s \t%u", val ? "bset" : "bclr", s);
}

void vcpu::swap_op(uint16_t inst) {
    // SWAP Rd: 1001 010d dddd 0010 (swaps high and low nibbles; no flags affected)
    uint8_t d = static_cast<uint8_t>((inst >> 4u) & 0x1Fu);
    uint8_t v = load_from_reg(d);
    uint8_t res = static_cast<uint8_t>((v << 4u) | (v >> 4u));
    store_to_reg(d, res);
    DEBUG_PRINT("\t swap \tr%u; 0x%02x -> 0x%02x", d, v, res);
}

void vcpu::bst_bld(uint16_t inst) {
    // BLD Rd, b: 1111 100d dddd 0bbb (bit 9 == 0: Rd(b) <- T)
    // BST Rr, b: 1111 101r rrrr 0bbb (bit 9 == 1: T <- Rr(b))
    uint8_t reg = static_cast<uint8_t>((inst >> 4u) & 0x1Fu);
    uint8_t bit = static_cast<uint8_t>(inst & 0x7u);
    if (inst & 0x0200u) {
        uint8_t v = load_from_reg(reg);
        uint8_t b = static_cast<uint8_t>((v >> bit) & 1u);
        SET_BIT(*cpu_state.sreg, SREG_T_I, b);
        DEBUG_PRINT("\t bst \tr%u, %u", reg, bit);
    } else {
        uint8_t v = load_from_reg(reg);
        uint8_t t = static_cast<uint8_t>((*cpu_state.sreg >> SREG_T_I) & 1u);
        SET_BIT(v, bit, t);
        store_to_reg(reg, v);
        DEBUG_PRINT("\t bld \tr%u, %u", reg, bit);
    }
}

void vcpu::muls(uint16_t inst) {
    // MULS Rd, Rr: 0000 0010 dddd rrrr (signed 8x8 -> 16 in R1:R0; d,r in 16..31)
    uint8_t d = static_cast<uint8_t>(((inst >> 4u) & 0xFu) + 16u);
    uint8_t r = static_cast<uint8_t>((inst & 0xFu) + 16u);
    int8_t sd = static_cast<int8_t>(load_from_reg(d));
    int8_t sr = static_cast<int8_t>(load_from_reg(r));
    int16_t prod = static_cast<int16_t>(static_cast<int16_t>(sd) * static_cast<int16_t>(sr));
    uint16_t uprod = static_cast<uint16_t>(prod);
    store_to_reg16(R0, uprod);
    SET_BIT(*cpu_state.sreg, SREG_C_I, (uprod >> 15u) & 1u);
    SET_BIT(*cpu_state.sreg, SREG_Z_I, (uprod == 0u) ? 1u : 0u);
    DEBUG_PRINT("\t muls \tr%u, r%u", d, r);
}

void vcpu::ijmp_icall(uint16_t inst) {
    uint16_t z = load_from_reg16(ZL) & 0x3FFFu;
    if (inst & 0x0100u) {
        // ICALL: push return address (PC + 1), then PC <- Z
        uint16_t ret_addr = (cpu_state.pc + 1u) & 0x3FFFu;
        uint16_t sp = get_sp();
        store_to_data(sp, static_cast<uint8_t>(ret_addr & 0xFFu));
        store_to_data(static_cast<uint16_t>(sp - 1u), static_cast<uint8_t>((ret_addr >> 8u) & 0xFFu));
        set_sp(static_cast<uint16_t>(sp - 2u));
        DEBUG_PRINT("\t icall \tZ=0x%04x", z);
    } else {
        DEBUG_PRINT("\t ijmp \tZ=0x%04x", z);
    }
    cpu_state.pc = z;
}

void vcpu::mulsu_fmul(uint16_t inst) {
    uint8_t d = static_cast<uint8_t>(((inst >> 4u) & 0x7u) + 16u);
    uint8_t r = static_cast<uint8_t>((inst & 0x7u) + 16u);
    uint8_t vd = load_from_reg(d);
    uint8_t vr = load_from_reg(r);
    uint8_t op = static_cast<uint8_t>(((inst >> 6u) & 0x2u) | ((inst >> 3u) & 0x1u));
    uint16_t raw = 0;
    if (op == 1u) { // FMUL (unsigned * unsigned)
        raw = static_cast<uint16_t>(static_cast<uint16_t>(vd) * static_cast<uint16_t>(vr));
    } else if (op == 2u) { // FMULS (signed * signed)
        int16_t p = static_cast<int16_t>(static_cast<int16_t>(static_cast<int8_t>(vd)) *
                                         static_cast<int16_t>(static_cast<int8_t>(vr)));
        raw = static_cast<uint16_t>(p);
    } else { // MULSU (0) / FMULSU (3): signed * unsigned
        int16_t p = static_cast<int16_t>(static_cast<int16_t>(static_cast<int8_t>(vd)) *
                                         static_cast<int16_t>(vr));
        raw = static_cast<uint16_t>(p);
    }
    uint8_t carry = static_cast<uint8_t>((raw >> 15u) & 1u);
    uint16_t res = (op == 0u) ? raw : static_cast<uint16_t>(raw << 1u);
    store_to_reg16(R0, res);
    SET_BIT(*cpu_state.sreg, SREG_C_I, carry);
    SET_BIT(*cpu_state.sreg, SREG_Z_I, (res == 0u) ? 1u : 0u);
}

void vcpu::reti(uint16_t inst) {
    ret(inst);
    SET_BIT(*cpu_state.sreg, SREG_I_I, 1u);
    irq_delay_ = true;
    request_jit_break();
    DEBUG_PRINT("\t reti");
}

void vcpu::brbs_brbc(uint16_t inst) {
    // BRBS s, k: 1111 00kk kkkk ksss (branch if SREG(s) == 1)
    // BRBC s, k: 1111 01kk kkkk ksss (branch if SREG(s) == 0)
    int8_t k = sign_extend_7(inst >> 3u);
    uint8_t s = static_cast<uint8_t>(inst & 0x7u);
    bool branch_if_clear = (inst & 0x0400u) != 0u;
    bool flag_set = ((*cpu_state.sreg >> s) & 1u) != 0u;
    if (flag_set != branch_if_clear) {
        cpu_state.pc = static_cast<uint16_t>(cpu_state.pc + k);
    }
    DEBUG_PRINT("\t %s \t%u, .%i", branch_if_clear ? "brbc" : "brbs", s, static_cast<int>(k) * 2);
}

/**
 * SUB – Subtract Without Carry
 * @param inst
 * Opcode: 0001 10rd dddd rrrr
 * Rd ← Rd - Rr
 */

void vcpu::sub(uint16_t inst) {
    uint16_t r = ARITH_RADDR(inst);
    uint16_t d = (inst >> 4u) & 0x1fu;

    uint8_t R = load_from_reg(r);
    uint8_t D = load_from_reg(d);

    uint8_t res = alu(ALU_SUB, D, R, cpu_state.sreg);
    store_to_reg(d, res);

    DEBUG_PRINT("\t sub\t r%i, r%i; (%i-%i = %i)", d, r, D, R, res);
}

void vcpu::adiw_sbiw(uint16_t inst) {
    bool is_sbiw = (inst & (1u << 8u)) != 0u;
    if (is_sbiw) {
        sbiw(inst);
    } else {
        adiw(inst);
    }
}

/**
 * SBIW – Subtract Immediate from Word
 * @param inst
 * Opcode: 1001 0111 KKdd KKKK
 * Rd+1:Rd ← Rd+1:Rd - K
 */

void vcpu::sbiw(uint16_t inst) {
    uint8_t arr[] = {24, 26, 28, 30};
    uint8_t d = arr[(inst >> 4u) & 0x3u];
    uint8_t K = (inst & 0xfu) | ((inst >> 2u) & 0x30u);

    uint16_t Rd = load_from_reg16(d);

    uint16_t res = alu(ALU_SUBW, Rd, K, cpu_state.sreg);
    store_to_reg16(d, res);

    DEBUG_PRINT("\t sbiw \tr%i, 0x%02x; (%i-%i = %i)[0x%02x]", d, K, Rd, K, res, res);
}

/**
 * ADIW – Add Immediate to Word
 * @param inst
 * Opcode: 1001 0110 KKdd KKKK
 * Rd+1:Rd ← Rd+1:Rd + K
 */

void vcpu::adiw(uint16_t inst) {
    uint8_t arr[] = {24, 26, 28, 30};
    uint8_t d = arr[(inst >> 4u) & 0x3u];
    uint16_t K = (inst & 0xfu) | ((inst >> 2u) & 0x30u);

    uint16_t Rd = load_from_reg16(d);

    uint16_t res = alu(ALU_ADDW, Rd, K, cpu_state.sreg);

    store_to_reg16(d, res);

    DEBUG_PRINT("\t adiw \tr%i, %i", d, K);
}

/**
 * SUBI – Subtract Immediate
 * @param inst
 * Opcode: 0101 KKKK dddd KKKK
 * Rd ← Rd - K
 *
 * SBCI – Subtract Immediate with Carry SBI – Set Bit in I/O Register
 * @param inst
 * Opcode: 0100 KKKK dddd KKKK
 * Rd ← Rd - K - C
 */

void vcpu::subi_sbci(uint16_t inst, int cmd) {
    uint16_t d = ((inst & 0xf0u) >> 4u) + 16u;
    uint8_t K = (inst & 0xfu) | (inst & 0xf00u) >> 4u;
#ifdef ATMEGAVM_TRACE
    uint8_t c = *cpu_state.sreg & C;
#endif
    uint8_t Rd = load_from_reg(d);
    uint8_t res = alu(cmd, Rd, K, cpu_state.sreg);
    store_to_reg(d, res);

#ifdef ATMEGAVM_TRACE
    if (cmd == ALU_SUB) {
        DEBUG_PRINT("\t subi \tr%i, 0x%02x; \t %i; (%i-%i = %i)", d, K, K, Rd, K, res);
    } else if (cmd == ALU_SBC) {
        DEBUG_PRINT("\t sbci \tr%i, 0x%02x; \t %i; (%i-%i-%i = %i)", d, K, K, Rd, K, c, res);
    }
#endif
}

/**
 * ADC – Add with Carry
 * @param inst
 * Opcode: 0001 11rd dddd rrrr
 * Rd ← Rd + Rr + C
 */

void vcpu::adc(uint16_t inst) {
    uint16_t d = (inst >> 4u) & 0x1fu;
    uint16_t r = (inst & 0xfu) | ((inst >> 5u) & 0x10u);

#ifdef ATMEGAVM_TRACE
    uint8_t c = (*cpu_state.sreg & C);
#endif

    uint8_t Rr = load_from_reg(r);
    uint8_t Rd = load_from_reg(d);

    uint8_t res = alu(ALU_ADC, Rd, Rr, cpu_state.sreg);

    store_to_reg(d, res);

    DEBUG_PRINT("\t adc \tr%i, r%i; (%i+%i+%i = %i) \t ", d, r, Rd, Rr, c, res);
}

/**
 * ADD – Add without Carry
 * @param inst
 * Opcode: 0000 11rd dddd rrrr
 * Rd ← Rd + Rr
 */

void vcpu::add(uint16_t inst) {
    uint16_t d = (inst >> 4u) & 0x1fu;
    uint16_t r = (inst & 0xfu) | ((inst >> 5u) & 0x10u);

#ifdef ATMEGAVM_TRACE
    uint8_t c = (*cpu_state.sreg & C);
#endif

    uint8_t Rr = load_from_reg(r);
    uint8_t Rd = load_from_reg(d);

    uint8_t res = alu(ALU_ADD, Rd, Rr, cpu_state.sreg);
    store_to_reg(d, res);

    DEBUG_PRINT("\t add \tr%i, r%i; (%i+%i+%i = %i) \t ", d, r, Rd, Rr, c, res);

}

/**
 * MOVW – Copy Register Word
 * @param inst
 * Opcode: 0000 0001 dddd rrrr
 * Rd+1:Rd ← Rr+1:Rr
 */

void vcpu::movw(uint16_t inst) { //Todo umbauen zu store_to_reg16
    uint8_t r = (inst & 0xfu) << 1u;
    uint8_t d = ((inst >> 4u) & 0xfu) << 1u;

    uint16_t R = load_from_reg16(r);

    store_to_reg16(d, R);

    DEBUG_PRINT("\t movw \t r%i, r%i", d, r);
}

/**
 * NOP – No Operation
 * @param inst
 * Opcode: 0000 0000 0000 0000
 * No
 */

void vcpu::nop(uint16_t inst) {
    DEBUG_PRINT("\t nop \t");
}

/**
 * SBI - Set Bit in I/O Register
 * @param inst
 * Opcode: 1001 1010 AAAA Abbb
 * I/O(A,b) <- 1
 */

/**
 * CBI - Clear Bit in I/O Register
 * @param inst
 * Opcode: 1001 1000 AAAA Abbb
 * I/O(A,b) <- 0
 */

void vcpu::sbi_cbi(uint16_t inst) {
    bool sbi = (inst & 0x200) == 0x200u;
    uint8_t b = inst & 0x7u;
    uint8_t a = (inst >> 3u) & 0x1fu;
    uint8_t A = load_from_io(a);

    SET_BIT(A, b, sbi);


    store_to_io(a, A);
    if(sbi) DEBUG_PRINT("\t sbi \t0x%02x, %i", a, b);
    else DEBUG_PRINT("\t cbi \t0x%02x, %i", a, b);
}

/**
 * LDX
 *
 * (i)      1001 000d dddd 1100     Rd <- (X)
 * (ii)     1001 000d dddd 1101     Rd <- (X); X++;
 * (iii)    1001 000d dddd 1110     X--; Rd <- (X)
 *
 */

void vcpu::ldx(uint16_t inst) {

    uint16_t d = (inst >> 4u) & 0x1fu;
    uint16_t X = load_from_reg16(XL);
    uint8_t type = inst & 0xfu;

    if (type == 0xCu) { //12 (i) LD Rd, X
        uint8_t val_X = load_from_data(X);
        store_to_reg(d, val_X);
        DEBUG_PRINT("\t ld \tr%i, X; X:0x%04x (X):0x%02x", d, X, val_X);
    } else if (type == 0xDu) { //13 (ii) LD Rd, X+
        uint8_t val_X = load_from_data(X);
        store_to_reg(d, val_X);
        X++;
        store_to_reg16(XL, X);
        DEBUG_PRINT("\t ld \tr%i, X+; X:0x%04x (X):0x%02x", d, X, val_X);
    } else if (type == 0xEu) { //14 (iii) LD Rd, -X
        X--;
        store_to_reg16(XL, X);
        uint8_t val_X = load_from_data(X);
        store_to_reg(d, val_X);
        DEBUG_PRINT("\t ld \tr%i, -X; X:0x%04x (X):0x%02x", d, X, val_X);
    }

}

#ifdef __clang__
#pragma clang diagnostic pop
#endif
