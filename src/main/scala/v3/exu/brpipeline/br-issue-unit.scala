package boom.v3.exu

import chisel3._
import chisel3.util._

import org.chipsalliance.cde.config.Parameters

import boom.v3.common._
import boom.v3.util._

object BrIssueUnit {
    def isZeroOffsetJalr(uop: MicroOp): Bool =
        uop.is_jalr && uop.imm_packed(LONGEST_IMM_SZ - 1, 8) === 0.U

    def isBiqJalr(uop: MicroOp): Bool =
        isZeroOffsetJalr(uop)

    def usesSlot(uop: MicroOp): Bool =
        (uop.is_br || isBiqJalr(uop)) && uop.allocate_brtag
}

class BrFtqResp(implicit p: Parameters) extends BoomBundle
  with boom.v3.ifu.HasBoomFrontendParameters
{
    val entry    = new boom.v3.ifu.FTQBundle
    val next_val = Bool()
    val next_pc  = UInt(vaddrBitsExtended.W)
}

class BrIssueUnit (
    val numIssueSlots: Int,
    val numWritePorts: Int,
    val dispatchWidth: Int
) (implicit p : Parameters) extends BoomModule
  with boom.v3.ifu.HasBoomFrontendParameters
{
    require(numIssueSlots == maxBrCount)

    val io = IO(new Bundle{
        val dis_uops = Input(Vec(dispatchWidth, new MicroOp()))
        val dis_fire = Input(Vec(dispatchWidth, Bool()))
        val dispatchToBIQ = Input(Vec(dispatchWidth, Bool()))
        val read_pending = Input(Vec(dispatchWidth, UInt(2.W)))
        val refill_resp = Flipped(Valid(new BrReadResponse))

        val ftq_req = Decoupled(UInt(log2Ceil(ftqSz).W))
        val ftq_resp = Input(new BrFtqResp)

        val brupdate = Input(new BrUpdateInfo())
        val write_ports = Flipped(Vec(numWritePorts, Valid(new RegisterFileWritePort(maxPregSz, xLen))))
        val load_writeback = Input(Bool())
        val kill = Input(Bool())
        val brinfo = Output(Vec(numIssueSlots, new BrResolutionInfo()))
        val waiting_for_refill = Output(Bool())
        val waiting_for_writeback = Output(Bool())
    })

    val slots = Seq.fill(numIssueSlots)(Module(new BrIssueSlot(numWritePorts)))
    io.waiting_for_refill := slots.map(_.io.waiting_for_refill).reduce(_ || _)
    io.waiting_for_writeback := slots.map(_.io.waiting_for_writeback).reduce(_ || _)
    val enqueue = io.dis_fire.zip(io.dispatchToBIQ).map { case (fire, toBIQ) =>
        fire && toBIQ
    }

    for (lane <- 0 until dispatchWidth) {
        when(enqueue(lane)) {
            assert(io.dis_uops(lane).br_tag < numIssueSlots.U, "BIQ enqueue tag is out of range")
        }
    }

    // Single-entry in-flight FTQ request tracker for BIQ JALR prediction lookup.
    val ftq_pend_valid   = RegInit(false.B)
    val ftq_pend_tag     = Reg(UInt(brTagSz.W))
    val ftq_pend_br_mask = Reg(UInt(maxBrCount.W))
    val ftq_pend_pc_lob  = Reg(UInt(log2Ceil(icBlockBytes).W))

    val req_cands = VecInit((0 until numIssueSlots).map { tag =>
        slots(tag).io.ftq_req_valid && !(ftq_pend_valid && ftq_pend_tag === tag.U)
    })
    val prio_cands = VecInit((0 until numIssueSlots).map { tag =>
        req_cands(tag) && slots(tag).io.rs1_ready
    })
    val has_prio = prio_cands.asUInt.orR
    val has_any  = req_cands.asUInt.orR
    val sel_tag  = Mux(has_prio, PriorityEncoder(prio_cands), PriorityEncoder(req_cands))

    io.ftq_req.valid := has_any
    io.ftq_req.bits  := VecInit(slots.map(_.io.ftq_idx))(sel_tag)

    when (io.kill) {
        ftq_pend_valid := false.B
    } .elsewhen (io.ftq_req.fire) {
        ftq_pend_valid   := true.B
        ftq_pend_tag     := sel_tag
        ftq_pend_br_mask := GetNewBrMask(io.brupdate, VecInit(slots.map(_.io.br_mask))(sel_tag))
        ftq_pend_pc_lob  := VecInit(slots.map(_.io.pc_lob))(sel_tag)
    } .otherwise {
        ftq_pend_valid := false.B
    }

    val resp_live = ftq_pend_valid && !io.kill && !IsKilledByBranch(io.brupdate, ftq_pend_br_mask)
    val resp_cfi_idx = ((ftq_pend_pc_lob ^
        Mux(io.ftq_resp.entry.start_bank === 1.U, 1.U << log2Ceil(bankBytes), 0.U)))(log2Ceil(fetchWidth), 1)
    // Fold !next_pc(0) into resp_cfi_ok so unaligned cold/stale FTQ next_pc entries always mispredict
    // without requiring bit-0 masking inside every BrIssueSlot comparator.
    val resp_cfi_ok = io.ftq_resp.next_val &&
        !io.ftq_resp.next_pc(0) &&
        io.ftq_resp.entry.cfi_idx.valid &&
        (io.ftq_resp.entry.cfi_idx.bits === resp_cfi_idx)
    assert(!(io.refill_resp.valid && resp_live), "BIQ refill and FTQ fill must not collide")
    val shared_fill_data = Cat(
        io.refill_resp.bits.data(xLen - 1, vaddrBitsExtended + 1),
        Mux(resp_live, Cat(resp_cfi_ok, io.ftq_resp.next_pc), io.refill_resp.bits.data(vaddrBitsExtended, 0))
    )

    // Decode already assigned a unique tag to each in-flight branch.
    for ((slot, tag) <- slots.map(_.io).zipWithIndex) {
        val writes = enqueue.zip(io.dis_uops).map { case (valid, uop) =>
            valid && uop.br_tag === tag.U
        }
        slot.in_uop.valid := writes.reduce(_ || _)
        slot.in_uop.bits := Mux1H(writes, io.dis_uops)
        slot.in_read_pending := Mux1H(writes, io.read_pending)
        slot.refill.valid := io.refill_resp.valid && io.refill_resp.bits.req.br_tag === tag.U
        slot.refill.bits.addr := io.refill_resp.bits.req.addr
        slot.refill.bits.data := shared_fill_data

        slot.ftq_fill.valid := resp_live && (ftq_pend_tag === tag.U)
        slot.ftq_fill.bits := io.ftq_resp.next_val

        assert(PopCount(writes) <= 1.U, "Multiple BIQ enqueues share a branch tag")
        when(slot.in_uop.valid) {
            assert(!slot.valid, "BIQ enqueue reuses an occupied branch tag")
        }

        slot.kill := io.kill
        slot.brupdate := io.brupdate
        slot.write_ports <> io.write_ports
        slot.load_writeback := io.load_writeback
        io.brinfo(tag) := slot.brinfo
        io.brinfo(tag).uop.br_tag := tag.U
    }
}
