# OOK_Demo
MIT License.
On Off Keying demo using GNU Radio Companion and Python along with 2 HackRF One SDR's.

GNU Radio Companion Flowgraph Files:
- ook_rx (with filter and agc).grc
- ook_tx.grc

The above implement OOK TX and RX abilities and send a constant data source of 01010011000111 forever.

The files in the `python` folder contain AI generated code that enhances the flograph files I created. This code works from the command line and send random packets at a given interval. This code also implements a preamble and crc into the packets.
