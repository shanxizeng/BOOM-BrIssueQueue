package boom.v3.exu

import chisel3._
import chisel3.util._

import org.chipsalliance.cde.config.Parameters

import boom.v3.common._
import boom.v3.util._

class BrReadBuffer (
    val enqWidth: Int,
    val deqWidth: Int,
    val bufferSize: Int
) (implicit p : Parameters) extends BoomModule
{
    val pregSz = log2Ceil(numIntPhysRegs)

    val io = IO(new Bundle{
        val enq = Vec(enqWidth, Flipped(DecoupledIO(UInt(pregSz.W))))
        val deq = Vec(deqWidth, DecoupledIO(UInt(pregSz.W)))
        val kill = Input(Bool())
    })

    val head = RegInit(0.U(log2Ceil(bufferSize).W))
    val tail = RegInit(0.U(log2Ceil(bufferSize).W))
    val size = RegInit(0.U(log2Ceil(bufferSize).W))

    val slots = Reg(Vec(bufferSize, UInt(pregSz.W)))

    io.enq.map(_.ready := size + enqWidth.asUInt <= bufferSize.asUInt)

    var new_tail = tail
    for (enq_req <- io.enq) {
        val next_tail = WireInit(new_tail)
        when(enq_req.valid) {
            slots(new_tail) := enq_req.bits
            next_tail := WrapInc(new_tail, bufferSize)
        }
        new_tail = next_tail
    }

    var new_head = head
    for (u <- 0 until deqWidth) {
        val next_head = WireInit(new_head)
        io.deq(u).valid := new_head =/= tail && io.deq(u).ready
        io.deq(u).bits := slots(new_head)
        when (io.deq(u).valid) {
            next_head := WrapInc(new_head, bufferSize)
        }
        new_head = next_head
    }
    // when(io.deq(0).valid) {
    //     printf("read from rf %x.", io.deq(0).bits);
    // }

    head := new_head
    tail := new_tail

    when(io.kill) {
        head := 0.U
        tail := 0.U
    }

    size := WrapAdd(new_tail, (~new_head) + 1.U, bufferSize)
}