package boom.v3.exu

import chisel3._
import chisel3.util._

import org.chipsalliance.cde.config.Parameters

import boom.v3.common._

object BrIssueUnit {
    def usesSlot(uop: MicroOp): Bool =
        uop.is_br && uop.allocate_brtag && uop.rs1_readable && uop.rs2_readable
}

class BrIssueUnit (
    val numIssueSlots: Int,
    val numWritePorts: Int,
    val dispatchWidth: Int
) (implicit p : Parameters) extends BoomModule
{
    require(numIssueSlots == maxBrCount)

    val io = IO(new Bundle{
        val dis_uops = Input(Vec(dispatchWidth, new MicroOp()))
        val dis_fire = Input(Vec(dispatchWidth, Bool()))

        val brupdate = Input(new BrUpdateInfo())
        val write_ports = Flipped(Vec(numWritePorts, Valid(new RegisterFileWritePort(maxPregSz, xLen))))
        val kill = Input(Bool())
        val brinfo = Output(Vec(numIssueSlots, new BrResolutionInfo()))
    })

    val slots = Seq.fill(numIssueSlots)(Module(new BrIssueSlot(numWritePorts)))
    val enqueue = io.dis_uops.zip(io.dis_fire).map { case (uop, fire) =>
        fire && BrIssueUnit.usesSlot(uop)
    }

    for (lane <- 0 until dispatchWidth) {
        when(enqueue(lane)) {
            assert(io.dis_uops(lane).br_tag < numIssueSlots.U, "BIQ enqueue tag is out of range")
        }
    }

    // Decode already assigned a unique tag to each in-flight branch.
    for ((slot, tag) <- slots.map(_.io).zipWithIndex) {
        val writes = enqueue.zip(io.dis_uops).map { case (valid, uop) =>
            valid && uop.br_tag === tag.U
        }
        slot.in_uop.valid := writes.reduce(_ || _)
        slot.in_uop.bits := Mux1H(writes, io.dis_uops)
        assert(PopCount(writes) <= 1.U, "Multiple BIQ enqueues share a branch tag")
        when(slot.in_uop.valid) {
            assert(!slot.valid, "BIQ enqueue reuses an occupied branch tag")
        }

        slot.kill := io.kill
        slot.brupdate := io.brupdate
        slot.write_ports <> io.write_ports
        io.brinfo(tag) := slot.brinfo
        io.brinfo(tag).uop.br_tag := tag.U
    }

}
