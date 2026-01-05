#!/usr/bin/env python3
# -*- coding: utf-8 -*-

#
# SPDX-License-Identifier: GPL-3.0
#
# GNU Radio Python Flow Graph - OOK Modulator with Packet Transmission
# Author: Modified for packet-based transmission
# Based on: ook tx (Wiley Irish)
# GNU Radio version: 3.10.12.0

from gnuradio import analog
from gnuradio import blocks
from gnuradio import gr
from gnuradio.filter import firdes
from gnuradio.fft import window
import sys
import signal
from argparse import ArgumentParser
from gnuradio.eng_arg import eng_float, intx
from gnuradio import eng_notation
from gnuradio import soapy
import threading
import time
import random
import struct
import numpy as np
from collections import deque


class PacketGenerator:
    """
    Generates structured packets with:
    - Preamble (sync word): 0xAAAAAAAA (alternating bits for clock recovery)
    - Length field (8 bits): packet payload length
    - Payload (N bytes): random data
    - CRC-8: simple checksum for error detection
    """
    
    PREAMBLE = 0xAAAAAAAA  # 32-bit alternating pattern
    PREAMBLE_BITS = 32
    
    @staticmethod
    def calculate_crc8(data):
        """Calculate simple CRC-8 checksum"""
        crc = 0
        for byte in data:
            crc ^= byte
            for _ in range(8):
                if crc & 0x80:
                    crc = (crc << 1) ^ 0x07  # CRC-8 polynomial
                else:
                    crc = crc << 1
                crc &= 0xFF
        return crc
    
    @staticmethod
    def bytes_to_bits(data):
        """Convert bytes to bit list (MSB first)"""
        bits = []
        for byte in data:
            for i in range(7, -1, -1):
                bits.append((byte >> i) & 1)
        return bits
    
    @staticmethod
    def bits_to_float_vector(bits):
        """Convert bit list to float vector for OOK modulation"""
        return tuple(float(b) for b in bits)
    
    @classmethod
    def generate_packet(cls, payload_length=32):
        """
        Generate a complete packet structure.
        
        Format:
        [Preamble (32 bits)] [Length (8 bits)] [Payload (N bytes)] [CRC-8 (8 bits)]
        
        Returns: tuple of bits for OOK transmission
        """
        # Preamble
        preamble_bits = cls.bytes_to_bits(
            struct.pack('>I', cls.PREAMBLE)
        )
        
        # Length field
        length_bits = cls.bytes_to_bits(
            struct.pack('B', payload_length)
        )
        
        # Random payload
        payload = bytes([random.randint(0, 255) for _ in range(payload_length)])
        payload_bits = cls.bytes_to_bits(payload)
        
        # CRC checksum
        crc = cls.calculate_crc8(payload)
        crc_bits = cls.bytes_to_bits(struct.pack('B', crc))
        
        # Combine all parts
        packet_bits = preamble_bits + length_bits + payload_bits + crc_bits
        
        return (
            cls.bits_to_float_vector(packet_bits),
            payload,
            crc
        )


class PacketStatistics:
    """Track transmission statistics"""
    
    def __init__(self, window_size=10):
        self.window_size = window_size
        self.packets_sent = 0
        self.total_bits_sent = 0
        self.packet_times = deque(maxlen=window_size)
        self.start_time = time.time()
        self.lock = threading.Lock()
    
    def record_packet(self, num_bits):
        """Record packet transmission"""
        with self.lock:
            self.packets_sent += 1
            self.total_bits_sent += num_bits
            self.packet_times.append(time.time())
    
    def get_stats(self):
        """Get current statistics"""
        with self.lock:
            elapsed = time.time() - self.start_time
            
            if len(self.packet_times) > 1:
                recent_interval = self.packet_times[-1] - self.packet_times[0]
                if recent_interval > 0:
                    throughput = (len(self.packet_times) - 1) / recent_interval
                else:
                    throughput = 0
            else:
                throughput = 0
            
            avg_rate = self.packets_sent / elapsed if elapsed > 0 else 0
            
            return {
                'packets_sent': self.packets_sent,
                'total_bits': self.total_bits_sent,
                'elapsed_time': elapsed,
                'avg_packet_rate': avg_rate,
                'recent_packet_rate': throughput
            }
    
    def print_stats(self):
        """Print formatted statistics"""
        stats = self.get_stats()
        print("\n" + "="*60)
        print("OOK Modulator Statistics")
        print("="*60)
        print(f"Packets Sent:        {stats['packets_sent']}")
        print(f"Total Bits:          {stats['total_bits']}")
        print(f"Elapsed Time:        {stats['elapsed_time']:.2f}s")
        print(f"Avg Packet Rate:     {stats['avg_packet_rate']:.2f} packets/s")
        print(f"Recent Packet Rate:  {stats['recent_packet_rate']:.2f} packets/s")
        print("="*60 + "\n")


class BitSource(gr.sync_block):
    """
    Custom GNU Radio block that generates packet bits on demand.
    Replaces the static vector source with dynamic packet generation.
    """
    def __init__(self, packet_gen, stats, packet_interval, payload_length):
        gr.sync_block.__init__(self,
            name="BitSource",
            in_sig=[],
            out_sig=[np.float32])
        self.packet_gen = packet_gen
        self.stats = stats
        self.packet_interval = packet_interval
        self.payload_length = payload_length
        self.packet_queue = deque()
        self.queue_lock = threading.Lock()
        self.current_packet = None
        self.packet_index = 0
        self.last_packet_time = time.time()
        self.transmitting = True
    
    def work(self, input_items, output_items):
        """Generate bits for transmission"""
        out = output_items[0]
        n_out = len(out)
        
        # Check if we need to generate a new packet
        current_time = time.time()
        if current_time - self.last_packet_time >= self.packet_interval:
            packet_bits, payload, crc = self.packet_gen.generate_packet(self.payload_length)
            with self.queue_lock:
                self.packet_queue.append((packet_bits, payload, crc))
            self.stats.record_packet(len(packet_bits))
            self.last_packet_time = current_time
            
            # Print packet info
            payload_hex = ' '.join([f'{b:02x}' for b in payload[:8]])
            if len(payload) > 8:
                payload_hex += ' ...'
            print(f"[PACKET {self.stats.packets_sent}] Len={len(packet_bits)} bits, "
                  f"Payload: {payload_hex}, CRC={crc:02x}")
        
        # Fill output buffer with bits from current packet
        idx = 0
        while idx < n_out:
            # If no current packet, get next from queue
            if self.current_packet is None or self.packet_index >= len(self.current_packet):
                with self.queue_lock:
                    if len(self.packet_queue) > 0:
                        packet_bits, _, _ = self.packet_queue.popleft()
                        self.current_packet = packet_bits
                        self.packet_index = 0
                    else:
                        # No packets available, send zeros
                        out[idx] = 0.0
                        idx += 1
                        continue
            
            # Output bit from current packet
            out[idx] = self.current_packet[self.packet_index]
            self.packet_index += 1
            idx += 1
        
        return n_out
    
    def stop(self):
        """Stop transmission"""
        self.transmitting = False
        return gr.sync_block.stop(self)


class OOKPacketModulator(gr.top_block):
    """
    OOK Modulator that transmits structured packets with configurable
    transmission interval and statistics reporting.
    """

    def __init__(self, packet_interval=0.5, payload_length=32):
        gr.top_block.__init__(self, "OOK Packet Transmitter", catch_exceptions=True)
        self.flowgraph_started = threading.Event()
        
        # Configuration
        self.packet_interval = packet_interval
        self.payload_length = payload_length
        self.packet_gen = PacketGenerator()
        self.stats = PacketStatistics()
        self.transmitting = False

        ##################################################
        # Variables
        ##################################################
        self.samp_rate = samp_rate = 2e6
        self.baud_rate = baud_rate = 1000
        self.repeat_factor = repeat_factor = int(samp_rate / baud_rate)
        self.center_freq = center_freq = 433e6
        self.carrier_freq = carrier_freq = 10e3

        ##################################################
        # Blocks
        ##################################################
        self.soapy_hackrf_sink_0 = None
        dev = 'driver=hackrf'
        stream_args = ''
        tune_args = ['']
        settings = ['']

        self.soapy_hackrf_sink_0 = soapy.sink(dev, "fc32", 1, '',
                                  stream_args, tune_args, settings)
        self.soapy_hackrf_sink_0.set_sample_rate(0, samp_rate)
        self.soapy_hackrf_sink_0.set_bandwidth(0, samp_rate)
        self.soapy_hackrf_sink_0.set_frequency(0, center_freq)
        self.soapy_hackrf_sink_0.set_gain(0, 'AMP', False)
        self.soapy_hackrf_sink_0.set_gain(0, 'VGA', min(max(24, 0.0), 47.0))
        
        # Custom bit source block
        self.bit_source_0 = BitSource(
            self.packet_gen, 
            self.stats, 
            packet_interval, 
            payload_length
        )
        
        self.blocks_repeat_0 = blocks.repeat(gr.sizeof_float*1, repeat_factor)
        self.blocks_multiply_xx_0 = blocks.multiply_vcc(1)
        self.blocks_float_to_complex_0 = blocks.float_to_complex(1)
        self.analog_sig_source_x_0 = analog.sig_source_c(samp_rate, analog.GR_COS_WAVE, carrier_freq, 1, 0, 0)


        ##################################################
        # Connections
        ##################################################
        self.connect((self.analog_sig_source_x_0, 0), (self.blocks_multiply_xx_0, 1))
        self.connect((self.blocks_float_to_complex_0, 0), (self.blocks_multiply_xx_0, 0))
        self.connect((self.blocks_multiply_xx_0, 0), (self.soapy_hackrf_sink_0, 0))
        self.connect((self.blocks_repeat_0, 0), (self.blocks_float_to_complex_0, 0))
        self.connect((self.bit_source_0, 0), (self.blocks_repeat_0, 0))


    def get_samp_rate(self):
        return self.samp_rate

    def set_samp_rate(self, samp_rate):
        self.samp_rate = samp_rate
        self.set_repeat_factor(int(self.samp_rate / self.baud_rate))
        self.analog_sig_source_x_0.set_sampling_freq(self.samp_rate)
        self.soapy_hackrf_sink_0.set_sample_rate(0, self.samp_rate)
        self.soapy_hackrf_sink_0.set_bandwidth(0, self.samp_rate)

    def get_baud_rate(self):
        return self.baud_rate

    def set_baud_rate(self, baud_rate):
        self.baud_rate = baud_rate
        self.set_repeat_factor(int(self.samp_rate / self.baud_rate))

    def get_repeat_factor(self):
        return self.repeat_factor

    def set_repeat_factor(self, repeat_factor):
        self.repeat_factor = repeat_factor
        self.blocks_repeat_0.set_interpolation(self.repeat_factor)

    def get_center_freq(self):
        return self.center_freq

    def set_center_freq(self, center_freq):
        self.center_freq = center_freq
        self.soapy_hackrf_sink_0.set_frequency(0, self.center_freq)

    def get_carrier_freq(self):
        return self.carrier_freq

    def set_carrier_freq(self, carrier_freq):
        self.carrier_freq = carrier_freq
        self.analog_sig_source_x_0.set_frequency(self.carrier_freq)


def main(top_block_cls=OOKPacketModulator, options=None):
    parser = ArgumentParser(description="OOK Packet Modulator")
    parser.add_argument(
        '--interval',
        type=float,
        default=0.5,
        help='Packet transmission interval in seconds (default: 0.5s)'
    )
    parser.add_argument(
        '--payload-len',
        type=int,
        default=32,
        help='Payload length in bytes (default: 32)'
    )
    parser.add_argument(
        '--stats-interval',
        type=float,
        default=5.0,
        help='Statistics display interval in seconds (default: 5.0s)'
    )
    
    args = parser.parse_args()
    
    tb = top_block_cls(
        packet_interval=args.interval,
        payload_length=args.payload_len
    )
    
    print("\n" + "="*60)
    print("OOK Packet Modulator Configuration")
    print("="*60)
    print(f"Packet Interval:     {args.interval}s")
    print(f"Payload Length:      {args.payload_len} bytes")
    print(f"Stats Interval:      {args.stats_interval}s")
    print(f"Center Frequency:    {tb.get_center_freq()/1e6:.1f} MHz")
    print(f"Carrier Frequency:   {tb.get_carrier_freq()/1e3:.1f} kHz")
    print(f"Sample Rate:         {tb.get_samp_rate()/1e6:.1f} MS/s")
    print(f"Baud Rate:           {tb.get_baud_rate()} baud")
    print("="*60 + "\n")

    def sig_handler(sig=None, frame=None):
        print("\nShutting down...")
        tb.stop()
        tb.wait()
        tb.stats.print_stats()
        sys.exit(0)

    signal.signal(signal.SIGINT, sig_handler)
    signal.signal(signal.SIGTERM, sig_handler)

    tb.start()
    tb.flowgraph_started.set()
    
    # Statistics reporting thread
    def stats_thread():
        while tb.bit_source_0.transmitting:
            try:
                time.sleep(args.stats_interval)
                if tb.bit_source_0.transmitting:
                    tb.stats.print_stats()
            except:
                break
    
    stats_t = threading.Thread(target=stats_thread, daemon=True)
    stats_t.start()

    try:
        input('Press Enter to quit: ')
    except EOFError:
        pass
    
    sig_handler()


if __name__ == '__main__':
    main()
