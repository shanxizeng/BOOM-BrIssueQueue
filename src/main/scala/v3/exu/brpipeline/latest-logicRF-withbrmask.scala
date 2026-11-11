package boom.v3.exu

import chisel3._
import chisel3.util._

import org.chipsalliance.cde.config.Parameters

import boom.v3.common._
import boom.v3.util._

class LatestLogicRFWithBrMask (
    plWidth: Int,
    numWritePorts: Int
) (implicit p: Parameters) extends BoomModule
{
    val pregSz = log2Ceil(numIntPhysRegs)

    val logicRegs = RegInit(VecInit(Seq.fill(32){0.U(xLen.W)}))
    val phyIdx = RegInit(VecInit(-1.S(pregSz.W) +: Seq.fill(31){-2.S(pregSz.W)}))

    val br_mask = RegInit(VecInit(Seq.fill(32){0.U(maxBrCount.W)}))

    val io = IO(new Bundle{
        val dec_fire = Input(Vec(plWidth, Bool()))
        val dec_uops = Input(Vec(plWidth, new MicroOp()))

        val dis_fire = Input(Vec(plWidth, Bool()))
        val dis_uops = Input(Vec(plWidth, new MicroOp()))

        val kill     = Input(Bool())
        val brupdate = Input(new BrUpdateInfo())

        val rs1_valid = Output(Vec(plWidth, Bool()))
        val rs1_data  = Output(Vec(plWidth, UInt(xLen.W)))
        val rs2_valid = Output(Vec(plWidth, Bool()))
        val rs2_data  = Output(Vec(plWidth, UInt(xLen.W)))
        
        val write_ports = Flipped(Vec(numWritePorts, Valid(new RegisterFileWritePort(maxPregSz, xLen))))
    })

    val dec_fire = Wire(Vec(plWidth, Bool()))
    val dec_uops = Wire(Vec(plWidth, new MicroOp()))
    val dis_fire = Wire(Vec(plWidth, Bool()))
    val dis_uops = Wire(Vec(plWidth, new MicroOp()))

    dec_fire := io.dec_fire
    dec_uops := io.dec_uops
    dis_fire := io.dis_fire
    dis_uops := io.dis_uops

    val dec_rs1 = Reg(Vec(plWidth, UInt(lregSz.W)))
    val dec_rs2 = Reg(Vec(plWidth, UInt(lregSz.W)))
    val dec_dst = Reg(Vec(plWidth, UInt(lregSz.W)))
    val dec_vld = Reg(Vec(plWidth, Bool()))

    // 写回数据
    for (wport <- io.write_ports) {
        for (w <- 1 until 32) {
            when (wport.valid && wport.bits.addr === phyIdx(w).asUInt) {
                logicRegs(w) := wport.bits.data
                phyIdx(w) := -1.S
            }
        }
    }

    br_mask.map(u => u := GetNewBrMask(io.brupdate, u))

    for (w <- 0 until plWidth) {

        // assert(!dis_fire(w) || (dec_dst(w) === dis_uops(w).ldst && (dec_vld(w) || dis_uops(w).ldst === 0.U)))

        dec_rs1(w) := Mux(dec_fire(w), dec_uops(w).lrs1, dec_rs1(w))
        dec_rs2(w) := Mux(dec_fire(w), dec_uops(w).lrs2, dec_rs2(w))
        dec_dst(w) := Mux(dec_fire(w), dec_uops(w).ldst, dec_dst(w))

        when (dec_fire(w)) {
            dec_vld(w) := dec_uops(w).ldst =/= 0.U && dec_uops(w).dst_rtype === RT_FIX // true.B
        } .elsewhen (dis_fire(w)) {
            dec_vld(w) := false.B
        }

        // 使用最新重命名结果更新物理寄存器号
        when (dis_fire(w) && dis_uops(w).dst_rtype === RT_FIX && dis_uops(w).ldst =/= 0.U) {
            phyIdx(dis_uops(w).ldst) := dis_uops(w).pdst.asSInt
            br_mask(dis_uops(w).ldst) := dis_uops(w).br_mask
        }
    }

    // 读取数据，考虑同一组内，前面指令的影响
    // ！！！没有旁路！！！需要考虑如何保证数据准确（应该在下一个模块中，分发当周期维护，类似wakeup）
    for (w <- 0 until plWidth) {
        io.rs1_valid(w) := (0 until w).foldLeft(phyIdx(dec_rs1(w)) === -1.S) ((u, v) =>
            !(dec_dst(v) === dec_rs1(w) && dec_vld(v)) && u)
        io.rs2_valid(w) := (0 until w).foldLeft(phyIdx(dec_rs2(w)) === -1.S) ((u, v) =>
            !(dec_dst(v) === dec_rs2(w) && dec_vld(v)) && u)
    }

    // io.rs1_valid := dec_rs1.map(u => phyIdx(u) === -1.S)
    io.rs1_data  := dec_rs1.map(u => logicRegs(u))
    // io.rs2_valid := dec_rs2.map(u => phyIdx(u) === -1.S)
    io.rs2_data  := dec_rs2.map(u => logicRegs(u))

    for (w <- 1 until 32) {
        when(IsKilledByBranch(io.brupdate, br_mask(w))) {
            phyIdx(w) := -2.S
        }
    }

    when (io.kill) {
        for (w <- 1 until 32) {
            phyIdx(w) := -2.S
        }
    }
}