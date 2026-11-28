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

        val kill = Input(Bool())
        val brupdate = Input(new BrUpdateInfo())

        val write_ports = Flipped(Vec(numWritePorts, Valid(new RegisterFileWritePort(maxPregSz, xLen))))
        val brinfo = Output(new BrResolutionInfo())
        val valid = Output(Bool())
    })

    val valid = RegInit(false.B)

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
            when (!next_rs1_valid && wport.bits.addr === next_uop.prs1) {
                rs1_valid := true.B
                rs1_data  := wport.bits.data
            }
            // when (wport.bits.addr === next_rs2) {
            when (!next_rs2_valid && wport.bits.addr === next_uop.prs2) {
                rs2_valid := true.B
                rs2_data  := wport.bits.data
            }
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

    val result_eq = Wire(Bool())
    val result_lt = Wire(Bool())

    result_eq := rs1_data === rs2_data
    result_lt := Cat(Mux(is_unsigned, 0.U(1.W), ~rs1_data(xLen - 1)), rs1_data) < Cat(Mux(is_unsigned, 0.U(1.W), ~rs2_data(xLen - 1)), rs2_data)

    when (valid && rs1_valid && rs2_valid && !io.kill && !IsKilledByBranch(io.brupdate, slot_uop)) {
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