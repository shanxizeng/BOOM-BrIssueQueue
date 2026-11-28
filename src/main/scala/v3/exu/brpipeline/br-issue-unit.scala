package boom.v3.exu

import chisel3._
import chisel3.util._

import org.chipsalliance.cde.config.Parameters

import boom.v3.common._
import boom.v3.util._

class BrIssueUnit (
    val numIssueSlots: Int,
    val issueWidth: Int,
    val numWritePorts: Int,
    val dispatchWidth: Int
) (implicit p : Parameters) extends BoomModule
{
    val io = IO(new Bundle{
        val dis_uops = Input(Vec(dispatchWidth, new MicroOp()))
        val dis_fire = Input(Vec(dispatchWidth, Bool()))
        val dis_ready = Output(Vec(dispatchWidth, Bool()))

        val brupdate = Input(new BrUpdateInfo())
        val write_ports = Flipped(Vec(numWritePorts, Valid(new RegisterFileWritePort(maxPregSz, xLen))))
        val kill = Input(Bool())
        val brinfo = Output(Vec(numIssueSlots, new BrResolutionInfo()))
    })

    val slots = for (i <- 0 until numIssueSlots) yield { val slot = Module(new BrIssueSlot(numWritePorts)); slot }
    // val slots = Seq.fill(numIssueSlots)(Module(new BrIssueSlot(numWritePorts)))
    val slotsio = VecInit(slots.map(_.io))

    // Default: no enqueue
    for (s <- slotsio) {
        s.in_uop.valid := false.B
        s.in_uop.bits := DontCare
    }


    //// allocate logic

    var already_allocated = VecInit(slotsio.map(_.valid))

    for (u <- 0 until dispatchWidth) {
        var next_already_allocated = already_allocated
        var allocated = WireInit(false.B)
        val allocated_at = WireInit(VecInit(Seq.fill(numIssueSlots){false.B}))
        for (v <- 0 until numIssueSlots) {
            val temp_already_allocated = Wire(Vec(numIssueSlots, Bool()))
            val temp_allocated = WireInit(allocated)
            temp_already_allocated := next_already_allocated
            when(!allocated && !next_already_allocated(v)) {
                temp_allocated := true.B
                allocated_at(v) := true.B
                temp_already_allocated(v) := true.B
            }
            next_already_allocated = temp_already_allocated
            allocated = temp_allocated
        }
        io.dis_ready(u) := allocated
        for (v <- 0 until numIssueSlots) {
            when(allocated_at(v) && io.dis_fire(u) && io.dis_uops(u).is_br && io.dis_uops(u).rs1_readable && io.dis_uops(u).rs2_readable) {
                slotsio(v).in_uop.valid := true.B
                slotsio(v).in_uop.bits := io.dis_uops(u)
            }
        }
        already_allocated = next_already_allocated
    }

    //// allocate logic end.

    //// head and tail logic

    // val head = RegInit(0.U(log2Ceil(numIssueSlots).W))
    // val tail = RegInit(0.U(log2Ceil(numIssueSlots).W))

    // var new_tail = WireInit(tail)

    // for (u <- 0 until dispatchWidth) {
    //     io.dis_ready(u) := !(new_tail === head && slotsio(head).valid)
    //     val next_tail = Wire(UInt(log2Ceil(numIssueSlots).W))
    //     next_tail := new_tail
    //     when(io.dis_fire(u) && io.dis_uops(u).is_br //&& 
    //         // (io.dis_uops(u).prs1_busy || io.dis_uops(u).rs1_valid) &&
    //         // (io.dis_uops(u).prs2_busy || io.dis_uops(u).rs2_valid)
    //         ) {
    //         slotsio(new_tail).in_uop.valid := true.B
    //         slotsio(new_tail).in_uop.bits := io.dis_uops(u)
    //         next_tail := WrapInc(new_tail, numIssueSlots)
    //     }
    //     // when (io.dis_fire(u) && io.dis_uops(u).is_br && !(
    //     //     (io.dis_uops(u).prs1_busy || io.dis_uops(u).rs1_valid) &&
    //     //     (io.dis_uops(u).prs2_busy || io.dis_uops(u).rs2_valid)
    //     // )) {
    //     //     printf("cant dispatch %x into br_iss_unit. %d %d %d %d\n", io.dis_uops(u).debug_pc, 
    //     //         io.dis_uops(u).prs1_busy, io.dis_uops(u).prs2_busy, io.dis_uops(u).rs1_valid, io.dis_uops(u).rs2_valid)
    //     // }
    //     new_tail = next_tail
    // }

    // tail := new_tail

    // var new_head = WireInit(head)

    // for (u <- 0 until dispatchWidth) {
    //     val next_head = Wire(UInt(log2Ceil(numIssueSlots).W))
    //     next_head := new_head
    //     when(new_head =/= tail && !slotsio(new_head).valid) {
    //         next_head := WrapInc(new_head, numIssueSlots)
    //     }
    //     new_head = next_head
    // }
    // head := new_head

    // when(io.kill) {
    //     head := 0.U
    //     tail := 0.U
    // }

    //// head and tail logic end.

    for (slot <- slotsio) {
        slot.kill := io.kill
        slot.brupdate := io.brupdate
        slot.write_ports <> io.write_ports
    }

    (io.brinfo zip slotsio.map(_.brinfo)).foreach { case (u, v) => u := v }

}