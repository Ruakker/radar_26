#!/usr/bin/env python3
# -*- coding: utf-8 -*-

#
# SPDX-License-Identifier: GPL-3.0
#
# GNU Radio Python Flow Graph
# Title: Not titled yet
# GNU Radio version: 3.10.1.1

from gnuradio import analog
import math
from gnuradio import blocks
from gnuradio import digital
from gnuradio import filter
from gnuradio.filter import firdes
from gnuradio import gr
from gnuradio.fft import window
import sys
import signal
from argparse import ArgumentParser
from gnuradio.eng_arg import eng_float, intx
from gnuradio import eng_notation
from gnuradio import iio
from gnuradio import zeromq
import default_epy_block_0 as epy_block_0  # embedded python block
import default_epy_block_0_0 as epy_block_0_0  # embedded python block
import default_epy_block_0_0_0_0 as epy_block_0_0_0_0  # embedded python block
import default_epy_block_0_0_0_0_0 as epy_block_0_0_0_0_0  # embedded python block
import default_epy_block_1 as epy_block_1  # embedded python block
import default_epy_block_1_0 as epy_block_1_0  # embedded python block


def snipfcn_snippet_0(self):
    import threading
    import zmq
    import struct

    def zmq_control_thread(tb):
        """
        这是一个独立的守护线程，专门负责监听 ZMQ 端口并控制流图。
        tb 代表 top_block，也就是当前运行的整个流图实例。
        """
        # 1. 初始化 ZMQ SUB (订阅者) 节点
        context = zmq.Context()
        socket = context.socket(zmq.PULL)
        socket.bind("tcp://127.0.0.1:5555")  # 绑定本地 5555 端口

        print("[ZMQ 监听已启动] 等待控制指令 (1, 2, 3)...")

        # 2. 开启死循环，持续监听网络端口
        while True:
            try:
                # 阻塞等待，直到收到字符串消息
                msg = socket.recv()
                if len(msg) != 1:
                    print(f"[警告] 收到非法长度: {len(msg)}，忽略")
                    continue

                external_cmd = msg[0]
                print(external_cmd)

                # 3. 指令校验与映射逻辑
                if external_cmd in [1, 2, 3]:
                    # 核心动作：调用 GRC 自动生成的变量修改函数
                    # 注意：如果你的变量名不叫 path_select，这里需要对应修改
                    tb.set_path_select(external_cmd)

                    print(f"[成功] 收到外部指令: {external_cmd}，底层 Selector 已切换至端口: out{external_cmd - 1}")
                else:
                    print(f"[警告] 收到未知指令: {external_cmd}，保持当前线路不变。")

            except Exception as e:
                # 防止非数字字符串导致程序崩溃
                print(f"[线程异常] {type(e).__name__}: {e}")
                pass

    # ==========================================
    # 下面是启动线程的执行代码 (只在初始化时运行一次)
    # ==========================================
    # 创建一个线程来运行上面的监听函数，并将 self (即流图本身) 作为参数传给 tb
    t = threading.Thread(target=zmq_control_thread, args=(self,))
    # 设置为守护线程：当 GNU Radio 流图被关闭时，这个监听线程也会立刻自动退出
    t.daemon = True
    # 启动线程
    t.start()


def snippets_main_after_init(tb):
    snipfcn_snippet_0(tb)


class default(gr.top_block):

    def __init__(self):
        gr.top_block.__init__(self, "Not titled yet", catch_exceptions=True)

        ##################################################
        # Variables
        ##################################################
        self.samp_rate_two = samp_rate_two = 1000000
        self.samp_rate_one = samp_rate_one = 1000000
        self.samp_rate_Three = samp_rate_Three = 1000000
        self.samp_rate = samp_rate = 1000000
        self.Symbol_rate_two = Symbol_rate_two = 1/0.000052
        self.Symbol_rate_one = Symbol_rate_one = 1/0.000052
        self.Symbol_rate_Three = Symbol_rate_Three = 1/0.000052
        self.Symbol_rate = Symbol_rate = 1/0.000052
        self.SPS_two = SPS_two = samp_rate_two/Symbol_rate_two
        self.SPS_one = SPS_one = samp_rate_one/Symbol_rate_one
        self.SPS_Three = SPS_Three = samp_rate_Three/Symbol_rate_Three
        self.SPS = SPS = samp_rate/Symbol_rate
        self.Bandwidth_two = Bandwidth_two = 860000
        self.Bandwidth_one = Bandwidth_one = 940000
        self.Bandwidth_Three = Bandwidth_Three = 250000
        self.Bandwidth = Bandwidth = 540000
        self.f_delta_two = f_delta_two = (Bandwidth_two/2)-(samp_rate_two/SPS_two)
        self.f_delta_one = f_delta_one = (Bandwidth_one/2)-(samp_rate_one/SPS_one)
        self.f_delta_Three = f_delta_Three = (Bandwidth_Three/2)-(samp_rate_Three/SPS_Three)
        self.f_delta = f_delta = (Bandwidth/2)-(samp_rate/SPS)
        self.samp_rate_low_two = samp_rate_low_two = 1000000/13
        self.samp_rate_low_one = samp_rate_low_one = 1000000/13
        self.samp_rate_low_Three = samp_rate_low_Three = 1000000/13
        self.samp_rate_low = samp_rate_low = 1000000/13
        self.path_select = path_select = 3
        self.center_frequency_two = center_frequency_two = 432500000
        self.center_frequency_one = center_frequency_one = 432200000
        self.center_frequency_Three = center_frequency_Three = 432800000
        self.center_frequency = center_frequency = 433200000
        self.Sensitivity_two = Sensitivity_two = 2*math.pi*f_delta_two/samp_rate_two
        self.Sensitivity_one = Sensitivity_one = 2*math.pi*f_delta_one/samp_rate_one
        self.Sensitivity_Three = Sensitivity_Three = 2*math.pi*f_delta_Three/samp_rate_Three
        self.Sensitivity = Sensitivity = 2*math.pi*f_delta/samp_rate
        self.SPS_low_two = SPS_low_two = 4
        self.SPS_low_one = SPS_low_one = 4
        self.SPS_low_Three = SPS_low_Three = 4
        self.SPS_low = SPS_low = 4
        self.NOP_two = NOP_two = 8192
        self.NOP_one = NOP_one = 8192
        self.NOP_Three = NOP_Three = 8192
        self.NOP = NOP = 8192
        self.BT_two = BT_two = 0.35
        self.BT_one = BT_one = 0.35
        self.BT_Three = BT_Three = 0.35
        self.BT = BT = 0.35

        ##################################################
        # Blocks
        ##################################################
        self.zeromq_push_sink_0_0_0_0_0_0 = zeromq.push_sink(gr.sizeof_char, 1, 'tcp://127.0.0.1:5556', 100, False, -1)
        self.zeromq_push_sink_0_0_0_0_0 = zeromq.push_sink(gr.sizeof_char, 1, 'tcp://127.0.0.1:5557', 100, False, -1)
        self.rational_resampler_xxx_0_0_1 = filter.rational_resampler_fff(
                interpolation=1,
                decimation=13,
                taps=[],
                fractional_bw=0)
        self.rational_resampler_xxx_0_0_0 = filter.rational_resampler_fff(
                interpolation=1,
                decimation=13,
                taps=[],
                fractional_bw=0)
        self.iio_pluto_source_0 = iio.fmcomms2_source_fc32('ip:192.168.2.1' if 'ip:192.168.2.1' else iio.get_pluto_uri(), [True, True], 32768)
        self.iio_pluto_source_0.set_len_tag_key('packet_len')
        self.iio_pluto_source_0.set_frequency(center_frequency)
        self.iio_pluto_source_0.set_samplerate(samp_rate*4)
        self.iio_pluto_source_0.set_gain_mode(0, 'manual')
        self.iio_pluto_source_0.set_gain(0, 55)
        self.iio_pluto_source_0.set_quadrature(True)
        self.iio_pluto_source_0.set_rfdc(True)
        self.iio_pluto_source_0.set_bbdc(True)
        self.iio_pluto_source_0.set_filter_params('Auto', '', 0, 0)
        self.freq_xlating_fir_filter_xxx_0_0_2 = filter.freq_xlating_fir_filter_ccc(4, firdes.low_pass(1, 4000000, 400000, 100000), -1110769, samp_rate*4)
        self.freq_xlating_fir_filter_xxx_0_0_1 = filter.freq_xlating_fir_filter_ccc(4, firdes.low_pass(1,samp_rate*3,270000,50000), 0, samp_rate*4)
        self.freq_xlating_fir_filter_xxx_0_0_0_0 = filter.freq_xlating_fir_filter_ccc(4, firdes.low_pass(1, 4000000, 125000, 25000), -505769, samp_rate*4)
        self.freq_xlating_fir_filter_xxx_0_0_0 = filter.freq_xlating_fir_filter_ccc(4, firdes.low_pass(1,samp_rate_one*3,470000,50000), -1000000, samp_rate_one*4)
        self.freq_xlating_fir_filter_xxx_0_0 = filter.freq_xlating_fir_filter_ccc(4, firdes.low_pass(1, 4000000, 125000, 25000), 250769, samp_rate*4)
        self.freq_xlating_fir_filter_xxx_0 = filter.freq_xlating_fir_filter_ccc(4, firdes.low_pass(1, 4000000, 125000, 25000), 250769, samp_rate*4)
        self.fir_filter_xxx_0_0_1_0 = filter.fir_filter_fff(1, firdes.low_pass(1, samp_rate_low, 15000, 5000))
        self.fir_filter_xxx_0_0_1_0.declare_sample_delay(0)
        self.fir_filter_xxx_0_0_1 = filter.fir_filter_fff(1, firdes.low_pass(1, samp_rate_low, 15000, 5000))
        self.fir_filter_xxx_0_0_1.declare_sample_delay(0)
        self.epy_block_1_0 = epy_block_1_0.blk()
        self.epy_block_1 = epy_block_1.blk()
        self.epy_block_0_0_0_0_0 = epy_block_0_0_0_0_0.blk()
        self.epy_block_0_0_0_0 = epy_block_0_0_0_0.blk()
        self.epy_block_0_0 = epy_block_0_0.blk()
        self.epy_block_0 = epy_block_0.blk()
        self.digital_symbol_sync_xx_0_0_1 = digital.symbol_sync_ff(
            digital.TED_EARLY_LATE,
            int(SPS),
            0.04,
            1.0,
            1.0,
            1.5,
            1,
            digital.constellation_bpsk().base(),
            digital.IR_MMSE_8TAP,
            128,
            [])
        self.digital_symbol_sync_xx_0_0_0_1 = digital.symbol_sync_ff(
            digital.TED_ZERO_CROSSING,
            SPS_low,
            0.1,
            1.0,
            1.0,
            0.05,
            1,
            digital.constellation_bpsk().base(),
            digital.IR_MMSE_8TAP,
            128,
            [])
        self.digital_symbol_sync_xx_0_0_0_0 = digital.symbol_sync_ff(
            digital.TED_ZERO_CROSSING,
            SPS_low_one,
            0.010,
            1.0,
            1.0,
            0.005,
            1,
            digital.constellation_bpsk().base(),
            digital.IR_MMSE_8TAP,
            128,
            [])
        self.digital_symbol_sync_xx_0_0_0 = digital.symbol_sync_ff(
            digital.TED_EARLY_LATE,
            int(SPS),
            0.04,
            1.0,
            1.0,
            1.5,
            1,
            digital.constellation_bpsk().base(),
            digital.IR_MMSE_8TAP,
            128,
            [])
        self.digital_symbol_sync_xx_0_0 = digital.symbol_sync_ff(
            digital.TED_EARLY_LATE,
            int(SPS),
            0.06,
            1.0,
            1.0,
            1.5,
            1,
            digital.constellation_bpsk().base(),
            digital.IR_MMSE_8TAP,
            128,
            [])
        self.digital_symbol_sync_xx_0 = digital.symbol_sync_ff(
            digital.TED_EARLY_LATE,
            int(SPS),
            0.06,
            1.0,
            1.0,
            1.5,
            1,
            digital.constellation_bpsk().base(),
            digital.IR_MMSE_8TAP,
            128,
            [])
        self.digital_binary_slicer_fb_0_0_3 = digital.binary_slicer_fb()
        self.digital_binary_slicer_fb_0_0_2 = digital.binary_slicer_fb()
        self.digital_binary_slicer_fb_0_0_1 = digital.binary_slicer_fb()
        self.digital_binary_slicer_fb_0_0_0 = digital.binary_slicer_fb()
        self.digital_binary_slicer_fb_0_0 = digital.binary_slicer_fb()
        self.digital_binary_slicer_fb_0 = digital.binary_slicer_fb()
        self.blocks_uchar_to_float_0_0_1 = blocks.uchar_to_float()
        self.blocks_uchar_to_float_0_0_0 = blocks.uchar_to_float()
        self.blocks_uchar_to_float_0_0 = blocks.uchar_to_float()
        self.blocks_uchar_to_float_0 = blocks.uchar_to_float()
        self.blocks_selector_1_0 = blocks.selector(gr.sizeof_char*1,path_select-1,0)
        self.blocks_selector_1_0.set_enabled(True)
        self.blocks_selector_1 = blocks.selector(gr.sizeof_char*1,path_select-1,0)
        self.blocks_selector_1.set_enabled(True)
        self.blocks_selector_0_0 = blocks.selector(gr.sizeof_gr_complex*1,0,path_select-1)
        self.blocks_selector_0_0.set_enabled(True)
        self.blocks_selector_0 = blocks.selector(gr.sizeof_gr_complex*1,0,path_select-1)
        self.blocks_selector_0.set_enabled(True)
        self.blocks_moving_average_xx_0_0_1 = blocks.moving_average_ff(4, 1/4, 4000, 1)
        self.blocks_moving_average_xx_0_0_0 = blocks.moving_average_ff(4, 1/4, 4000, 1)
        self.blocks_moving_average_xx_0_0 = blocks.moving_average_ff(2, 30, 4000, 1)
        self.blocks_moving_average_xx_0 = blocks.moving_average_ff(2, 30, 4000, 1)
        self.blocks_float_to_uchar_0_0_1 = blocks.float_to_uchar()
        self.blocks_float_to_uchar_0_0_0 = blocks.float_to_uchar()
        self.blocks_float_to_uchar_0_0 = blocks.float_to_uchar()
        self.blocks_float_to_uchar_0 = blocks.float_to_uchar()
        self.blocks_file_sink_0 = blocks.file_sink(gr.sizeof_gr_complex*1, '/home/hero/projects/record/sdr/red.bin', True)
        self.blocks_file_sink_0.set_unbuffered(False)
        self.blocks_complex_to_mag_squared_0_0_1 = blocks.complex_to_mag_squared(1)
        self.blocks_complex_to_mag_squared_0_0_0 = blocks.complex_to_mag_squared(1)
        self.blocks_complex_to_mag_squared_0_0 = blocks.complex_to_mag_squared(1)
        self.blocks_complex_to_mag_squared_0 = blocks.complex_to_mag_squared(1)
        self.blocks_add_const_vxx_0_0_1 = blocks.add_const_ff(-0.45)
        self.blocks_add_const_vxx_0_0_0 = blocks.add_const_ff(-0.45)
        self.blocks_add_const_vxx_0_0 = blocks.add_const_ff(-0.45)
        self.blocks_add_const_vxx_0 = blocks.add_const_ff(-0.45)
        self.analog_simple_squelch_cc_0_0_0 = analog.simple_squelch_cc(-60, 0.1)
        self.analog_simple_squelch_cc_0_0 = analog.simple_squelch_cc(-60, 0.1)
        self.analog_quadrature_demod_cf_0_0_0_1 = analog.quadrature_demod_cf(samp_rate/(2*math.pi*f_delta))
        self.analog_quadrature_demod_cf_0_0_0_0 = analog.quadrature_demod_cf(samp_rate_one/(2*math.pi*f_delta_one))
        self.analog_agc_xx_0_0_1 = analog.agc_cc(1e-2, 1, 1.0)
        self.analog_agc_xx_0_0_1.set_max_gain(65536)
        self.analog_agc_xx_0_0_0 = analog.agc_cc(1e-2, 1, 1.0)
        self.analog_agc_xx_0_0_0.set_max_gain(65536)


        ##################################################
        # Connections
        ##################################################
        self.connect((self.analog_agc_xx_0_0_0, 0), (self.analog_quadrature_demod_cf_0_0_0_0, 0))
        self.connect((self.analog_agc_xx_0_0_1, 0), (self.analog_quadrature_demod_cf_0_0_0_1, 0))
        self.connect((self.analog_quadrature_demod_cf_0_0_0_0, 0), (self.rational_resampler_xxx_0_0_0, 0))
        self.connect((self.analog_quadrature_demod_cf_0_0_0_1, 0), (self.rational_resampler_xxx_0_0_1, 0))
        self.connect((self.analog_simple_squelch_cc_0_0, 0), (self.analog_agc_xx_0_0_1, 0))
        self.connect((self.analog_simple_squelch_cc_0_0_0, 0), (self.analog_agc_xx_0_0_0, 0))
        self.connect((self.blocks_add_const_vxx_0, 0), (self.digital_binary_slicer_fb_0, 0))
        self.connect((self.blocks_add_const_vxx_0_0, 0), (self.digital_binary_slicer_fb_0_0, 0))
        self.connect((self.blocks_add_const_vxx_0_0_0, 0), (self.digital_binary_slicer_fb_0_0_2, 0))
        self.connect((self.blocks_add_const_vxx_0_0_1, 0), (self.digital_binary_slicer_fb_0_0_3, 0))
        self.connect((self.blocks_complex_to_mag_squared_0, 0), (self.blocks_moving_average_xx_0, 0))
        self.connect((self.blocks_complex_to_mag_squared_0_0, 0), (self.blocks_moving_average_xx_0_0, 0))
        self.connect((self.blocks_complex_to_mag_squared_0_0_0, 0), (self.blocks_moving_average_xx_0_0_0, 0))
        self.connect((self.blocks_complex_to_mag_squared_0_0_1, 0), (self.blocks_moving_average_xx_0_0_1, 0))
        self.connect((self.blocks_float_to_uchar_0, 0), (self.epy_block_0, 0))
        self.connect((self.blocks_float_to_uchar_0_0, 0), (self.epy_block_0_0, 0))
        self.connect((self.blocks_float_to_uchar_0_0_0, 0), (self.epy_block_1, 0))
        self.connect((self.blocks_float_to_uchar_0_0_1, 0), (self.epy_block_1_0, 0))
        self.connect((self.blocks_moving_average_xx_0, 0), (self.blocks_add_const_vxx_0, 0))
        self.connect((self.blocks_moving_average_xx_0_0, 0), (self.blocks_add_const_vxx_0_0, 0))
        self.connect((self.blocks_moving_average_xx_0_0_0, 0), (self.blocks_add_const_vxx_0_0_0, 0))
        self.connect((self.blocks_moving_average_xx_0_0_1, 0), (self.blocks_add_const_vxx_0_0_1, 0))
        self.connect((self.blocks_selector_0, 0), (self.freq_xlating_fir_filter_xxx_0_0_0, 0))
        self.connect((self.blocks_selector_0, 2), (self.freq_xlating_fir_filter_xxx_0_0_0_0, 0))
        self.connect((self.blocks_selector_0, 1), (self.freq_xlating_fir_filter_xxx_0_0_2, 0))
        self.connect((self.blocks_selector_0_0, 1), (self.freq_xlating_fir_filter_xxx_0, 0))
        self.connect((self.blocks_selector_0_0, 2), (self.freq_xlating_fir_filter_xxx_0_0, 0))
        self.connect((self.blocks_selector_0_0, 0), (self.freq_xlating_fir_filter_xxx_0_0_1, 0))
        self.connect((self.blocks_selector_1, 0), (self.zeromq_push_sink_0_0_0_0_0, 0))
        self.connect((self.blocks_selector_1_0, 0), (self.zeromq_push_sink_0_0_0_0_0_0, 0))
        self.connect((self.blocks_uchar_to_float_0, 0), (self.digital_symbol_sync_xx_0, 0))
        self.connect((self.blocks_uchar_to_float_0_0, 0), (self.digital_symbol_sync_xx_0_0, 0))
        self.connect((self.blocks_uchar_to_float_0_0_0, 0), (self.digital_symbol_sync_xx_0_0_0, 0))
        self.connect((self.blocks_uchar_to_float_0_0_1, 0), (self.digital_symbol_sync_xx_0_0_1, 0))
        self.connect((self.digital_binary_slicer_fb_0, 0), (self.blocks_uchar_to_float_0, 0))
        self.connect((self.digital_binary_slicer_fb_0_0, 0), (self.blocks_uchar_to_float_0_0, 0))
        self.connect((self.digital_binary_slicer_fb_0_0_0, 0), (self.epy_block_0_0_0_0_0, 0))
        self.connect((self.digital_binary_slicer_fb_0_0_1, 0), (self.epy_block_0_0_0_0, 0))
        self.connect((self.digital_binary_slicer_fb_0_0_2, 0), (self.blocks_uchar_to_float_0_0_0, 0))
        self.connect((self.digital_binary_slicer_fb_0_0_3, 0), (self.blocks_uchar_to_float_0_0_1, 0))
        self.connect((self.digital_symbol_sync_xx_0, 0), (self.blocks_float_to_uchar_0, 0))
        self.connect((self.digital_symbol_sync_xx_0_0, 0), (self.blocks_float_to_uchar_0_0, 0))
        self.connect((self.digital_symbol_sync_xx_0_0_0, 0), (self.blocks_float_to_uchar_0_0_0, 0))
        self.connect((self.digital_symbol_sync_xx_0_0_0_0, 0), (self.digital_binary_slicer_fb_0_0_0, 0))
        self.connect((self.digital_symbol_sync_xx_0_0_0_1, 0), (self.digital_binary_slicer_fb_0_0_1, 0))
        self.connect((self.digital_symbol_sync_xx_0_0_1, 0), (self.blocks_float_to_uchar_0_0_1, 0))
        self.connect((self.epy_block_0, 0), (self.blocks_selector_1_0, 1))
        self.connect((self.epy_block_0_0, 0), (self.blocks_selector_1_0, 2))
        self.connect((self.epy_block_0_0_0_0, 0), (self.blocks_selector_1_0, 0))
        self.connect((self.epy_block_0_0_0_0_0, 0), (self.blocks_selector_1, 0))
        self.connect((self.epy_block_1, 0), (self.blocks_selector_1, 1))
        self.connect((self.epy_block_1_0, 0), (self.blocks_selector_1, 2))
        self.connect((self.fir_filter_xxx_0_0_1, 0), (self.digital_symbol_sync_xx_0_0_0_1, 0))
        self.connect((self.fir_filter_xxx_0_0_1_0, 0), (self.digital_symbol_sync_xx_0_0_0_0, 0))
        self.connect((self.freq_xlating_fir_filter_xxx_0, 0), (self.blocks_complex_to_mag_squared_0, 0))
        self.connect((self.freq_xlating_fir_filter_xxx_0_0, 0), (self.blocks_complex_to_mag_squared_0_0, 0))
        self.connect((self.freq_xlating_fir_filter_xxx_0_0_0, 0), (self.analog_simple_squelch_cc_0_0_0, 0))
        self.connect((self.freq_xlating_fir_filter_xxx_0_0_0_0, 0), (self.blocks_complex_to_mag_squared_0_0_1, 0))
        self.connect((self.freq_xlating_fir_filter_xxx_0_0_1, 0), (self.analog_simple_squelch_cc_0_0, 0))
        self.connect((self.freq_xlating_fir_filter_xxx_0_0_2, 0), (self.blocks_complex_to_mag_squared_0_0_0, 0))
        self.connect((self.iio_pluto_source_0, 0), (self.blocks_file_sink_0, 0))
        self.connect((self.iio_pluto_source_0, 0), (self.blocks_selector_0, 0))
        self.connect((self.iio_pluto_source_0, 0), (self.blocks_selector_0_0, 0))
        self.connect((self.rational_resampler_xxx_0_0_0, 0), (self.fir_filter_xxx_0_0_1_0, 0))
        self.connect((self.rational_resampler_xxx_0_0_1, 0), (self.fir_filter_xxx_0_0_1, 0))


    def get_samp_rate_two(self):
        return self.samp_rate_two

    def set_samp_rate_two(self, samp_rate_two):
        self.samp_rate_two = samp_rate_two
        self.set_SPS_two(self.samp_rate_two/self.Symbol_rate_two)
        self.set_Sensitivity_two(2*math.pi*self.f_delta_two/self.samp_rate_two)
        self.set_f_delta_two((self.Bandwidth_two/2)-(self.samp_rate_two/self.SPS_two))

    def get_samp_rate_one(self):
        return self.samp_rate_one

    def set_samp_rate_one(self, samp_rate_one):
        self.samp_rate_one = samp_rate_one
        self.set_SPS_one(self.samp_rate_one/self.Symbol_rate_one)
        self.set_Sensitivity_one(2*math.pi*self.f_delta_one/self.samp_rate_one)
        self.set_f_delta_one((self.Bandwidth_one/2)-(self.samp_rate_one/self.SPS_one))
        self.analog_quadrature_demod_cf_0_0_0_0.set_gain(self.samp_rate_one/(2*math.pi*self.f_delta_one))
        self.freq_xlating_fir_filter_xxx_0_0_0.set_taps(firdes.low_pass(1,self.samp_rate_one*3,470000,50000))

    def get_samp_rate_Three(self):
        return self.samp_rate_Three

    def set_samp_rate_Three(self, samp_rate_Three):
        self.samp_rate_Three = samp_rate_Three
        self.set_SPS_Three(self.samp_rate_Three/self.Symbol_rate_Three)
        self.set_Sensitivity_Three(2*math.pi*self.f_delta_Three/self.samp_rate_Three)
        self.set_f_delta_Three((self.Bandwidth_Three/2)-(self.samp_rate_Three/self.SPS_Three))

    def get_samp_rate(self):
        return self.samp_rate

    def set_samp_rate(self, samp_rate):
        self.samp_rate = samp_rate
        self.set_SPS(self.samp_rate/self.Symbol_rate)
        self.set_Sensitivity(2*math.pi*self.f_delta/self.samp_rate)
        self.set_f_delta((self.Bandwidth/2)-(self.samp_rate/self.SPS))
        self.analog_quadrature_demod_cf_0_0_0_1.set_gain(self.samp_rate/(2*math.pi*self.f_delta))
        self.freq_xlating_fir_filter_xxx_0_0_1.set_taps(firdes.low_pass(1,self.samp_rate*3,270000,50000))
        self.iio_pluto_source_0.set_samplerate(self.samp_rate*4)

    def get_Symbol_rate_two(self):
        return self.Symbol_rate_two

    def set_Symbol_rate_two(self, Symbol_rate_two):
        self.Symbol_rate_two = Symbol_rate_two
        self.set_SPS_two(self.samp_rate_two/self.Symbol_rate_two)

    def get_Symbol_rate_one(self):
        return self.Symbol_rate_one

    def set_Symbol_rate_one(self, Symbol_rate_one):
        self.Symbol_rate_one = Symbol_rate_one
        self.set_SPS_one(self.samp_rate_one/self.Symbol_rate_one)

    def get_Symbol_rate_Three(self):
        return self.Symbol_rate_Three

    def set_Symbol_rate_Three(self, Symbol_rate_Three):
        self.Symbol_rate_Three = Symbol_rate_Three
        self.set_SPS_Three(self.samp_rate_Three/self.Symbol_rate_Three)

    def get_Symbol_rate(self):
        return self.Symbol_rate

    def set_Symbol_rate(self, Symbol_rate):
        self.Symbol_rate = Symbol_rate
        self.set_SPS(self.samp_rate/self.Symbol_rate)

    def get_SPS_two(self):
        return self.SPS_two

    def set_SPS_two(self, SPS_two):
        self.SPS_two = SPS_two
        self.set_f_delta_two((self.Bandwidth_two/2)-(self.samp_rate_two/self.SPS_two))

    def get_SPS_one(self):
        return self.SPS_one

    def set_SPS_one(self, SPS_one):
        self.SPS_one = SPS_one
        self.set_f_delta_one((self.Bandwidth_one/2)-(self.samp_rate_one/self.SPS_one))

    def get_SPS_Three(self):
        return self.SPS_Three

    def set_SPS_Three(self, SPS_Three):
        self.SPS_Three = SPS_Three
        self.set_f_delta_Three((self.Bandwidth_Three/2)-(self.samp_rate_Three/self.SPS_Three))

    def get_SPS(self):
        return self.SPS

    def set_SPS(self, SPS):
        self.SPS = SPS
        self.set_f_delta((self.Bandwidth/2)-(self.samp_rate/self.SPS))

    def get_Bandwidth_two(self):
        return self.Bandwidth_two

    def set_Bandwidth_two(self, Bandwidth_two):
        self.Bandwidth_two = Bandwidth_two
        self.set_f_delta_two((self.Bandwidth_two/2)-(self.samp_rate_two/self.SPS_two))

    def get_Bandwidth_one(self):
        return self.Bandwidth_one

    def set_Bandwidth_one(self, Bandwidth_one):
        self.Bandwidth_one = Bandwidth_one
        self.set_f_delta_one((self.Bandwidth_one/2)-(self.samp_rate_one/self.SPS_one))

    def get_Bandwidth_Three(self):
        return self.Bandwidth_Three

    def set_Bandwidth_Three(self, Bandwidth_Three):
        self.Bandwidth_Three = Bandwidth_Three
        self.set_f_delta_Three((self.Bandwidth_Three/2)-(self.samp_rate_Three/self.SPS_Three))

    def get_Bandwidth(self):
        return self.Bandwidth

    def set_Bandwidth(self, Bandwidth):
        self.Bandwidth = Bandwidth
        self.set_f_delta((self.Bandwidth/2)-(self.samp_rate/self.SPS))

    def get_f_delta_two(self):
        return self.f_delta_two

    def set_f_delta_two(self, f_delta_two):
        self.f_delta_two = f_delta_two
        self.set_Sensitivity_two(2*math.pi*self.f_delta_two/self.samp_rate_two)

    def get_f_delta_one(self):
        return self.f_delta_one

    def set_f_delta_one(self, f_delta_one):
        self.f_delta_one = f_delta_one
        self.set_Sensitivity_one(2*math.pi*self.f_delta_one/self.samp_rate_one)
        self.analog_quadrature_demod_cf_0_0_0_0.set_gain(self.samp_rate_one/(2*math.pi*self.f_delta_one))

    def get_f_delta_Three(self):
        return self.f_delta_Three

    def set_f_delta_Three(self, f_delta_Three):
        self.f_delta_Three = f_delta_Three
        self.set_Sensitivity_Three(2*math.pi*self.f_delta_Three/self.samp_rate_Three)

    def get_f_delta(self):
        return self.f_delta

    def set_f_delta(self, f_delta):
        self.f_delta = f_delta
        self.set_Sensitivity(2*math.pi*self.f_delta/self.samp_rate)
        self.analog_quadrature_demod_cf_0_0_0_1.set_gain(self.samp_rate/(2*math.pi*self.f_delta))

    def get_samp_rate_low_two(self):
        return self.samp_rate_low_two

    def set_samp_rate_low_two(self, samp_rate_low_two):
        self.samp_rate_low_two = samp_rate_low_two

    def get_samp_rate_low_one(self):
        return self.samp_rate_low_one

    def set_samp_rate_low_one(self, samp_rate_low_one):
        self.samp_rate_low_one = samp_rate_low_one

    def get_samp_rate_low_Three(self):
        return self.samp_rate_low_Three

    def set_samp_rate_low_Three(self, samp_rate_low_Three):
        self.samp_rate_low_Three = samp_rate_low_Three

    def get_samp_rate_low(self):
        return self.samp_rate_low

    def set_samp_rate_low(self, samp_rate_low):
        self.samp_rate_low = samp_rate_low
        self.fir_filter_xxx_0_0_1.set_taps(firdes.low_pass(1, self.samp_rate_low, 15000, 5000))
        self.fir_filter_xxx_0_0_1_0.set_taps(firdes.low_pass(1, self.samp_rate_low, 15000, 5000))

    def get_path_select(self):
        return self.path_select

    def set_path_select(self, path_select):
        self.path_select = path_select
        self.blocks_selector_0.set_output_index(self.path_select-1)
        self.blocks_selector_0_0.set_output_index(self.path_select-1)
        self.blocks_selector_1.set_input_index(self.path_select-1)
        self.blocks_selector_1_0.set_input_index(self.path_select-1)

    def get_center_frequency_two(self):
        return self.center_frequency_two

    def set_center_frequency_two(self, center_frequency_two):
        self.center_frequency_two = center_frequency_two

    def get_center_frequency_one(self):
        return self.center_frequency_one

    def set_center_frequency_one(self, center_frequency_one):
        self.center_frequency_one = center_frequency_one

    def get_center_frequency_Three(self):
        return self.center_frequency_Three

    def set_center_frequency_Three(self, center_frequency_Three):
        self.center_frequency_Three = center_frequency_Three

    def get_center_frequency(self):
        return self.center_frequency

    def set_center_frequency(self, center_frequency):
        self.center_frequency = center_frequency
        self.iio_pluto_source_0.set_frequency(self.center_frequency)

    def get_Sensitivity_two(self):
        return self.Sensitivity_two

    def set_Sensitivity_two(self, Sensitivity_two):
        self.Sensitivity_two = Sensitivity_two

    def get_Sensitivity_one(self):
        return self.Sensitivity_one

    def set_Sensitivity_one(self, Sensitivity_one):
        self.Sensitivity_one = Sensitivity_one

    def get_Sensitivity_Three(self):
        return self.Sensitivity_Three

    def set_Sensitivity_Three(self, Sensitivity_Three):
        self.Sensitivity_Three = Sensitivity_Three

    def get_Sensitivity(self):
        return self.Sensitivity

    def set_Sensitivity(self, Sensitivity):
        self.Sensitivity = Sensitivity

    def get_SPS_low_two(self):
        return self.SPS_low_two

    def set_SPS_low_two(self, SPS_low_two):
        self.SPS_low_two = SPS_low_two

    def get_SPS_low_one(self):
        return self.SPS_low_one

    def set_SPS_low_one(self, SPS_low_one):
        self.SPS_low_one = SPS_low_one

    def get_SPS_low_Three(self):
        return self.SPS_low_Three

    def set_SPS_low_Three(self, SPS_low_Three):
        self.SPS_low_Three = SPS_low_Three

    def get_SPS_low(self):
        return self.SPS_low

    def set_SPS_low(self, SPS_low):
        self.SPS_low = SPS_low

    def get_NOP_two(self):
        return self.NOP_two

    def set_NOP_two(self, NOP_two):
        self.NOP_two = NOP_two

    def get_NOP_one(self):
        return self.NOP_one

    def set_NOP_one(self, NOP_one):
        self.NOP_one = NOP_one

    def get_NOP_Three(self):
        return self.NOP_Three

    def set_NOP_Three(self, NOP_Three):
        self.NOP_Three = NOP_Three

    def get_NOP(self):
        return self.NOP

    def set_NOP(self, NOP):
        self.NOP = NOP

    def get_BT_two(self):
        return self.BT_two

    def set_BT_two(self, BT_two):
        self.BT_two = BT_two

    def get_BT_one(self):
        return self.BT_one

    def set_BT_one(self, BT_one):
        self.BT_one = BT_one

    def get_BT_Three(self):
        return self.BT_Three

    def set_BT_Three(self, BT_Three):
        self.BT_Three = BT_Three

    def get_BT(self):
        return self.BT

    def set_BT(self, BT):
        self.BT = BT




def main(top_block_cls=default, options=None):
    tb = top_block_cls()
    snippets_main_after_init(tb)
    def sig_handler(sig=None, frame=None):
        tb.stop()
        tb.wait()

        sys.exit(0)

    signal.signal(signal.SIGINT, sig_handler)
    signal.signal(signal.SIGTERM, sig_handler)

    tb.start()

    try:
        input('Press Enter to quit: ')
    except EOFError:
        pass
    tb.stop()
    tb.wait()


if __name__ == '__main__':
    main()
