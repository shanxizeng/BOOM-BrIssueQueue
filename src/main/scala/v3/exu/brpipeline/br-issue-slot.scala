package boom.v3.exu

import chisel3._
import chisel3.util._

import org.chipsalliance.cde.config.Parameters

import boom.v3.common._
import boom.v3.util._

class BrFtqFill(implicit p: Parameters) extends BoomBundle {
    val data     = UInt(xLen.W)
    val next_val = Bool()
}

class BrIssueSlot (
    val numWritePorts: Int
) (implicit p: Parameters) extends BoomModule
  with boom.v3.ifu.HasBoomFrontendParameters
{
    val io = IO(new Bundle{
        val in_uop = Flipped(Valid(new MicroOp()))
        val in_read_pending = Input(UInt(2.W))
        val refill = Flipped(Valid(new RegisterFileWritePort(ipregSz, xLen)))
        val ftq_fill = Flipped(Valid(new BrFtqFill))

        val kill = Input(Bool())
        val brupdate = Input(new BrUpdateInfo())

        val write_ports = Flipped(Vec(numWritePorts, Valid(new RegisterFileWritePort(maxPregSz, xLen))))
        val load_writeback = Input(Bool())
        val brinfo = Output(new BrResolutionInfo())
        val valid = Output(Bool())
        val waiting_for_refill = Output(Bool())
        val waiting_for_writeback = Output(Bool())

        // JALR FTQ pre-read status exposed to BrIssueUnit
        val rs1_ready = Output(Bool())
        val ftq_req_valid = Output(Bool())
        val ftq_idx = Output(UInt(log2Ceil(ftqSz).W))
        val pc_lob = Output(UInt(log2Ceil(icBlockBytes).W))
        val br_mask = Output(UInt(maxBrCount.W))
    })

    val valid = RegInit(false.B)
    val ftq_deferred = RegInit(false.B)
    val read_pending = Reg(UInt(2.W))
    val next_read_pending = Mux(io.in_uop.valid, io.in_read_pending, read_pending)
    read_pending := next_read_pending

    val rs1_valid = Reg(Bool())
    val rs1_data  = Reg(UInt(xLen.W))
    val rs2_valid = Reg(Bool())
    val rs2_data  = Reg(UInt(xLen.W))

    val target_offset = Reg(SInt())

    val slot_uop  = RegInit(NullMicroOp)

    val next_rs1_valid = WireInit(rs1_valid)
    val next_rs1_data  = WireInit(rs1_data)
    val next_rs2_valid = WireInit(rs2_valid)
    val next_rs2_data  = WireInit(rs2_data)

    val next_uop       = WireInit(slot_uop)

    val is_eq = Reg(Bool())
    val is_neg = Reg(Bool())
    val is_unsigned = Reg(Bool())

    when(io.in_uop.valid) {
        valid := true.B
        ftq_deferred := false.B

        next_rs1_valid := io.in_uop.bits.rs1_valid
        next_rs1_data  := io.in_uop.bits.rs1_data
        next_rs2_valid := Mux(io.in_uop.bits.is_jalr, false.B, io.in_uop.bits.rs2_valid)
        next_rs2_data  := io.in_uop.bits.rs2_data
        assert(!io.in_uop.bits.is_jalr || !io.in_uop.bits.rs2_valid,
            "BIQ JALR must enqueue with rs2_valid=false before FTQ fill")

        target_offset := ImmGen(io.in_uop.bits.imm_packed, IS_B).asSInt

        next_uop := io.in_uop.bits

        is_eq := io.in_uop.bits.uopc === uopBEQ || io.in_uop.bits.uopc === uopBNE
        is_neg := io.in_uop.bits.uopc === uopBNE || io.in_uop.bits.uopc === uopBGE || io.in_uop.bits.uopc === uopBGEU
        is_unsigned := io.in_uop.bits.uopc === uopBGEU || io.in_uop.bits.uopc === uopBLTU
    }

    when (io.kill) {
        valid := false.B
        ftq_deferred := false.B
    }

    when (IsKilledByBranch(io.brupdate, next_uop)) {
        valid := false.B
        ftq_deferred := false.B
    }

    slot_uop := next_uop
    slot_uop.br_mask := GetNewBrMask(io.brupdate, next_uop)

    rs1_valid := next_rs1_valid
    rs1_data  := next_rs1_data
    rs2_valid := next_rs2_valid
    rs2_data  := next_rs2_data

    for (wport <- io.write_ports) {
        when (wport.valid) {
            when (!next_rs1_valid && !next_read_pending(0) && wport.bits.addr === next_uop.prs1) {
                rs1_valid := true.B
                rs1_data  := wport.bits.data
            }
            when (!next_uop.is_jalr && !next_rs2_valid && !next_read_pending(1) && wport.bits.addr === next_uop.prs2) {
                rs2_valid := true.B
                rs2_data  := wport.bits.data
            }
        }
    }

    when (io.refill.valid) {
        assert(!slot_uop.is_jalr, "BIQ JALR must not receive operand refill")
        val fillRs1 = read_pending(0) && !rs1_valid && io.refill.bits.addr === slot_uop.prs1
        val fillRs2 = read_pending(1) && !rs2_valid && io.refill.bits.addr === slot_uop.prs2
        assert(valid && (fillRs1 || fillRs2), "Branch read response has no waiting operand")
        when (fillRs1) {
            rs1_valid := true.B
            rs1_data := io.refill.bits.data
        }
        when (fillRs2) {
            rs2_valid := true.B
            rs2_data := io.refill.bits.data
        }
    }

    val live = valid && !io.kill && !IsKilledByBranch(io.brupdate, slot_uop)

    // FTQ prediction response populates rs2_data/rs2_valid for JALR slots.
    // Guard against stale responses colliding with a newly enqueued slot on the same tag.
    when (io.ftq_fill.valid && !io.in_uop.valid && live && slot_uop.is_jalr && !rs2_valid) {
        when (io.ftq_fill.bits.next_val || rs1_valid) {
            rs2_valid := true.B
            rs2_data  := io.ftq_fill.bits.data
            ftq_deferred := false.B
        } .otherwise {
            ftq_deferred := true.B
        }
    }

    val brinfo = Wire(new BrResolutionInfo)

    brinfo.valid          := false.B
    brinfo.mispredict     := false.B
    brinfo.uop            := slot_uop
    brinfo.cfi_type       := CFI_BR
    brinfo.taken          := false.B
    brinfo.pc_sel         := PC_PLUS4
    brinfo.jalr_target    := 0.U
    brinfo.target_offset  := target_offset

    // Select the comparison operands from registered slot state. The writeback
    // match qualifies the result in parallel with the data comparison.
    val waitRs1 = !rs1_valid && rs2_valid && !read_pending(0)
    val waitRs2 = !slot_uop.is_jalr && rs1_valid && !rs2_valid && !read_pending(1)
    val loadPort = io.write_ports(0).bits
    val compareRs1 = Mux(waitRs1, loadPort.data, rs1_data)
    val compareRs2 = Mux(waitRs2, loadPort.data, rs2_data)

    def encodeVirtualAddress(a0: UInt, ea: UInt): UInt = if (vaddrBitsExtended == vaddrBits) {
        ea
    } else {
        val a = a0.asSInt >> vaddrBits
        val msb = Mux(a === 0.S || a === -1.S, ea(vaddrBits), !ea(vaddrBits - 1))
        Cat(msb, ea(vaddrBits - 1, 0))
    }

    val encodedVa = encodeVirtualAddress(compareRs1, compareRs1)
    val jalrTarget = Cat(encodedVa(vaddrBitsExtended - 1, 1), 0.U(1.W))
    val eq_lo = compareRs1(vaddrBits - 1, 1) === compareRs2(vaddrBits - 1, 1)
    val eq_hi = (compareRs1(xLen - 1, vaddrBits) === compareRs2(xLen - 1, vaddrBits)) &&
                (compareRs1(0) === compareRs2(0))
    val result_eq = eq_lo && eq_hi
    val jalr_eq = eq_lo &&
                  (jalrTarget(vaddrBits) === compareRs2(vaddrBits)) &&
                  compareRs2(vaddrBitsExtended)
    val result_lt =
        Cat(Mux(is_unsigned, 0.U(1.W), ~compareRs1(xLen - 1)), compareRs1) <
        Cat(Mux(is_unsigned, 0.U(1.W), ~compareRs2(xLen - 1)), compareRs2)

    val loadHitRs1 = waitRs1 && (loadPort.addr === slot_uop.prs1)
    val loadHitRs2 = waitRs2 && (loadPort.addr === slot_uop.prs2)
    val loadCompletesBranch = !io.in_uop.valid && io.load_writeback && (loadHitRs1 || loadHitRs2)
    io.waiting_for_refill := live &&
        ((!rs1_valid && read_pending(0)) || (!slot_uop.is_jalr && !rs2_valid && read_pending(1)))
    io.waiting_for_writeback := live &&
        ((!rs1_valid && !read_pending(0)) || (!slot_uop.is_jalr && !rs2_valid && !read_pending(1)))

    when (live && ((rs1_valid && rs2_valid) || loadCompletesBranch)) {
        assert(slot_uop.prs1 =/= 0.U || compareRs1 === 0.U,
            "BIQ p0 rs1 operand must be zero when used for comparison")
        assert(slot_uop.is_jalr || slot_uop.prs2 =/= 0.U || compareRs2 === 0.U,
            "BIQ p0 rs2 operand must be zero when used for comparison")
        when (slot_uop.is_jalr) {
            assert(rs2_valid, "BIQ JALR must only resolve after FTQ fill sets rs2_valid")
            assert(jalr_eq === (Cat(0.U((xLen - vaddrBitsExtended - 1).W), 1.U(1.W), jalrTarget) === compareRs2),
                "Split JALR equality must match full 64-bit comparison")
        } .otherwise {
            assert(result_eq === (compareRs1 === compareRs2),
                "Split branch equality must match full 64-bit comparison")
        }
        brinfo.valid := true.B
        when (slot_uop.is_jalr) {
            brinfo.cfi_type    := CFI_JALR
            brinfo.pc_sel      := PC_JALR
            brinfo.taken       := true.B
            brinfo.mispredict  := !jalr_eq
            brinfo.jalr_target := jalrTarget
        } .otherwise {
            when (Mux(is_eq, result_eq ^ is_neg, result_lt ^ is_neg)) {
                brinfo.pc_sel := PC_BRJMP
                brinfo.taken  := true.B
                brinfo.mispredict := ~slot_uop.taken
            } .otherwise {
                brinfo.mispredict := slot_uop.taken
            }
        }
        valid := false.B
        ftq_deferred := false.B
    }

    io.brinfo := brinfo
    io.valid := valid
    io.rs1_ready := rs1_valid
    io.ftq_req_valid := live && slot_uop.is_jalr && !rs2_valid && (!ftq_deferred || rs1_valid)
    io.ftq_idx := slot_uop.ftq_idx
    io.pc_lob := slot_uop.pc_lob
    io.br_mask := slot_uop.br_mask
}
