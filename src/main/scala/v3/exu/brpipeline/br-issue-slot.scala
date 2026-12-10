package boom.v3.exu

import chisel3._
import chisel3.util._

import org.chipsalliance.cde.config.Parameters

import boom.v3.common._
import boom.v3.util._

class BrIssueSlot (
    val numWritePorts: Int
) (implicit p: Parameters) extends BoomModule
{
    val io = IO(new Bundle{
        val in_uop = Flipped(Valid(new MicroOp()))
        val in_read_pending = Input(UInt(2.W))
        val refill = Flipped(Valid(new RegisterFileWritePort(ipregSz, xLen)))

        val kill = Input(Bool())
        val brupdate = Input(new BrUpdateInfo())

        val write_ports = Flipped(Vec(numWritePorts, Valid(new RegisterFileWritePort(maxPregSz, xLen))))
        val load_writeback = Input(Bool())
        val brinfo = Output(new BrResolutionInfo())
        val valid = Output(Bool())
        val waiting_for_refill = Output(Bool())
        val waiting_for_writeback = Output(Bool())
    })

    val valid = RegInit(false.B)
    val read_pending = Reg(UInt(2.W))
    val next_read_pending = Mux(io.in_uop.valid, io.in_read_pending, read_pending)
    read_pending := next_read_pending

    val rs1_valid = Reg(Bool())
    val rs1_data  = Reg(UInt(xLen.W))
    val rs2_valid = Reg(Bool())
    val rs2_data  = Reg(UInt(xLen.W))

    val target_offset = Reg(SInt())

    val slot_uop  = RegInit(NullMicroOp)

    // val rs1 = Reg(UInt(pregSz.W))
    // val rs2 = Reg(UInt(pregSz.W))

    // val next_rs1 = WireInit(rs1)
    // val next_rs2 = WireInit(rs2)

    val next_rs1_valid = WireInit(rs1_valid)
    val next_rs1_data  = WireInit(rs1_data)
    val next_rs2_valid = WireInit(rs2_valid)
    val next_rs2_data  = WireInit(rs2_data)

    val next_uop       = WireInit(slot_uop)

    val is_eq = Reg(Bool())
    val is_neg = Reg(Bool())
    val is_unsigned = Reg(Bool())
    // val br_mask = Reg(UInt(maxBrCount.W))
    // val br_tag = Reg(UInt(brTagSz.W))

    when(io.in_uop.valid) {
        valid := true.B

        // next_rs1 := io.in_uop.bits.prs1
        // next_rs2 := io.in_uop.bits.prs2
        next_rs1_valid := io.in_uop.bits.rs1_valid
        next_rs1_data  := io.in_uop.bits.rs1_data
        next_rs2_valid := io.in_uop.bits.rs2_valid
        next_rs2_data  := io.in_uop.bits.rs2_data

        target_offset := ImmGen(io.in_uop.bits.imm_packed, IS_B).asSInt

        next_uop := io.in_uop.bits

        // val uopBEQ  = 24.U(UOPC_SZ.W)
        // val uopBNE  = 25.U(UOPC_SZ.W)
        // val uopBGE  = 26.U(UOPC_SZ.W)
        // val uopBGEU = 27.U(UOPC_SZ.W)
        // val uopBLT  = 28.U(UOPC_SZ.W)
        // val uopBLTU = 29.U(UOPC_SZ.W)
        // ge/geu => ~(lt/ltu)
        is_eq := io.in_uop.bits.uopc === uopBEQ || io.in_uop.bits.uopc === uopBNE
        is_neg := io.in_uop.bits.uopc === uopBNE || io.in_uop.bits.uopc === uopBGE || io.in_uop.bits.uopc === uopBGEU
        is_unsigned := io.in_uop.bits.uopc === uopBGEU || io.in_uop.bits.uopc === uopBLTU

        // br_mask := io.in_uop.bits.br_mask
        // br_tag  := io.in_uop.bits.br_tag
    }

    when (io.kill) {
        valid := false.B
    }

    when (IsKilledByBranch(io.brupdate, next_uop)) {
        valid := false.B
    }

    slot_uop := next_uop

    // when(!io.in_uop.valid) {
        slot_uop.br_mask := GetNewBrMask(io.brupdate, next_uop)
    // }

    rs1_valid := next_rs1_valid
    rs1_data  := next_rs1_data
    rs2_valid := next_rs2_valid
    rs2_data  := next_rs2_data

    // rs1 := next_rs1
    // rs2 := next_rs2

    for (wport <- io.write_ports) {
        when (wport.valid) {
            // when (wport.bits.addr === next_rs1) {
            when (!next_rs1_valid && !next_read_pending(0) && wport.bits.addr === next_uop.prs1) {
                rs1_valid := true.B
                rs1_data  := wport.bits.data
            }
            // when (wport.bits.addr === next_rs2) {
            when (!next_rs2_valid && !next_read_pending(1) && wport.bits.addr === next_uop.prs2) {
                rs2_valid := true.B
                rs2_data  := wport.bits.data
            }
        }
    }

    when (io.refill.valid) {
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

    val brinfo = Wire(new BrResolutionInfo)

    brinfo.valid          := false.B
    brinfo.mispredict     := false.B
    brinfo.uop            := slot_uop
    brinfo.cfi_type       := CFI_BR
    brinfo.taken          := false.B
    brinfo.pc_sel         := PC_PLUS4
    brinfo.jalr_target    := DontCare
    brinfo.target_offset  := target_offset

    // Select the comparison operands from registered slot state. The writeback
    // match qualifies the result in parallel with the data comparison.
    val waitRs1 = !rs1_valid && rs2_valid && !read_pending(0)
    val waitRs2 = rs1_valid && !rs2_valid && !read_pending(1)
    val loadPort = io.write_ports(0).bits
    val compareRs1 = Mux(waitRs1, loadPort.data, rs1_data)
    val compareRs2 = Mux(waitRs2, loadPort.data, rs2_data)
    val result_eq = compareRs1 === compareRs2
    val result_lt =
        Cat(Mux(is_unsigned, 0.U(1.W), ~compareRs1(xLen - 1)), compareRs1) <
        Cat(Mux(is_unsigned, 0.U(1.W), ~compareRs2(xLen - 1)), compareRs2)

    val live = valid && !io.kill && !IsKilledByBranch(io.brupdate, slot_uop)
    val loadHitRs1 = waitRs1 && (loadPort.addr === slot_uop.prs1)
    val loadHitRs2 = waitRs2 && (loadPort.addr === slot_uop.prs2)
    val loadCompletesBranch = !io.in_uop.valid && io.load_writeback && (loadHitRs1 || loadHitRs2)
    io.waiting_for_refill := live &&
        ((!rs1_valid && read_pending(0)) || (!rs2_valid && read_pending(1)))
    io.waiting_for_writeback := live &&
        ((!rs1_valid && !read_pending(0)) || (!rs2_valid && !read_pending(1)))

    when (live && ((rs1_valid && rs2_valid) || loadCompletesBranch)) {
        brinfo.valid := true.B
        when (Mux(is_eq, result_eq ^ is_neg, result_lt ^ is_neg)) {
            brinfo.pc_sel := PC_BRJMP
            brinfo.taken  := true.B
            brinfo.mispredict := ~slot_uop.taken
        } .otherwise {
            brinfo.mispredict := slot_uop.taken
        }
        valid := false.B
    }

    io.brinfo := brinfo
    io.valid := valid
}
