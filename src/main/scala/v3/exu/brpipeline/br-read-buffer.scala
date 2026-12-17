package boom.v3.exu

import chisel3._
import chisel3.util._

import org.chipsalliance.cde.config.Parameters

import boom.v3.common._
import boom.v3.util._

class BrReadRequest(implicit p: Parameters) extends BoomBundle
{
  val addr = UInt(ipregSz.W)
  val lreg = UInt(lregSz.W)
  val br_tag = UInt(brTagSz.W)
  val br_mask = UInt(maxBrCount.W)
  val refillSlot = Bool()
}

class BrReadResponse(implicit p: Parameters) extends BoomBundle
{
  val req = new BrReadRequest
  val data = UInt(xLen.W)
}

class BrReadBuffer(enqWidth: Int, bufferSize: Int)(implicit p: Parameters) extends BoomModule
{
  val io = IO(new Bundle {
    // Dispatch reserves capacity for all reads of a branch before asserting valid.
    val enq = Vec(enqWidth, Flipped(Valid(new BrReadRequest)))
    val free = Output(UInt(log2Ceil(bufferSize + 1).W))
    val deq = Decoupled(new BrReadRequest)
    val head_refill_slot = Output(Bool())
    val brupdate = Input(new BrUpdateInfo)
    val kill = Input(Bool())
  })

  val head = RegInit(0.U(log2Ceil(bufferSize).W))
  val tail = RegInit(0.U(log2Ceil(bufferSize).W))
  val count = RegInit(0.U(log2Ceil(bufferSize + 1).W))
  val slots = Reg(Vec(bufferSize, new BrReadRequest))
  val killed = Reg(Vec(bufferSize, Bool()))

  for (i <- 0 until bufferSize) {
    killed(i) := killed(i) || IsKilledByBranch(io.brupdate, slots(i).br_mask)
    slots(i).br_mask := GetNewBrMask(io.brupdate, slots(i).br_mask)
  }

  val empty = count === 0.U
  // Purely registered head status used to gate BIQ FTQ requests without coupling PRF read timing.
  io.head_refill_slot := !empty && slots(head).refillSlot
  val headKilled = killed(head) || IsKilledByBranch(io.brupdate, slots(head).br_mask)
  io.deq.valid := !io.kill && !empty && !headKilled
  io.deq.bits := slots(head)
  io.deq.bits.br_mask := GetNewBrMask(io.brupdate, slots(head).br_mask)

  // Drop squashed entries without using a PRF read cycle.
  val pop = !io.kill && !empty && (headKilled || io.deq.fire)
  val enqCount = PopCount(io.enq.map(_.valid))
  io.free := Mux(io.kill, 0.U, bufferSize.U - count)
  assert(enqCount <= io.free, "Branch read buffer enqueue exceeds available space")

  var nextTail = tail
  for (req <- io.enq) {
    when (req.valid) {
      slots(nextTail) := req.bits
      slots(nextTail).br_mask := GetNewBrMask(io.brupdate, req.bits.br_mask)
      killed(nextTail) := false.B
    }
    nextTail = Mux(req.valid, WrapInc(nextTail, bufferSize), nextTail)
  }

  when (pop) {
    head := WrapInc(head, bufferSize)
  }
  tail := nextTail
  count := (count +& enqCount) - pop.asUInt

  when (io.kill) {
    head := 0.U
    tail := 0.U
    count := 0.U
  }
}
