// SPDX-License-Identifier: MIT
//
// Simulation daemon: one executable per board (vsim_usdr, vsim_xsdr).

#include "server.h"
#include "usbip_server.h"
#include "../core/log.h"

#include <verilated.h>

#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <getopt.h>
#include <unistd.h>

using namespace vsim;

// Verilator calls it for $time
double sc_time_stamp()
{
    return (double)g_log_time_ps;
}

static void on_signal(int)
{
    Server::stop();
    UsbipServer::stop();
}

template <class Base>
static void list_models(const char* title)
{
    printf("%s\n", title);
    for (const auto& e : Registry<Base>::entries())
        printf("  %-10s %s\n", e.first.c_str(), e.second.description.c_str());
}

static void usage(const char* prog, Board* board)
{
    printf(
        "Usage: %s [options]\n"
        "\n"
        "Simulation daemon of the %s board: runs the gateware in Verilator, with\n"
        "models of the chips on the board, and serves the host library\n"
        "(usdr-lib built with -DENABLE_VERILATOR=ON) over a Unix socket.\n"
        "\n"
        "Link\n"
        "  -s, --socket PATH       socket to listen on (default verilator.sock);\n"
        "                          host memory is the file PATH.mmap\n"
        "      --once              exit when the first client disconnects\n"
        "      --no-iommu          do not check device access to host memory\n"
        "\n"
        "PCIe\n"
        "  -t, --tlp-dump FILE     write the header of every TLP with its logical\n"
        "                          time to FILE\n"
        "      --max-payload N     Max_Payload_Size in bytes (default 256)\n"
        "      --max-read-req N    Max_Read_Request_Size in bytes (default 512)\n"
        "      --cpl-delay N       clock cycles before the host answers a MemRd (default 8)\n"
        "      --tx-stall N        back-pressure on TLPs from the device, 0..999 permille\n"
        "      --host-gap N        clock cycles between two register accesses of the host\n"
        "                          (default 30, 240 ns: the pace of real MMIO)\n"
        "      --irq-latency N     clock cycles from an MSI to the reaction of the host\n"
        "                          (default 250, 2 us)\n"
        "\n"
        "USB (boards with a USB port)\n"
        "      --usb[=PORT]        start the board in USB mode and export it as a USB/IP\n"
        "                          device on 127.0.0.1:PORT (default 3240). Attach it with\n"
        "                            sudo modprobe vhci-hcd\n"
        "                            sudo usbip attach -r 127.0.0.1 -b 1-1\n"
        "                          and the host library sees a USB device\n"
        "      --usb-full-speed    the host port has no USB 2.0 capability: it does not\n"
        "                          answer the high speed chirp of the device, which then\n"
        "                          runs in full speed (12 Mb/s, as on a USB 1.1 port)\n"
        "      --usb-token-loss P  lose a token of the host (SOF, SETUP, IN, OUT, PING) with\n"
        "                          probability P, 0..1 (default 0: none is lost)\n"
        "      --usb-bad-crc P     send a token with a broken CRC5 / a DATA packet with a\n"
        "                          broken CRC16 with probability P, 0..1 (default 0)\n"
        "      --usb-seed N        seed of the random sequence of the two (default 1)\n"
        "      --usb-dump FILE     write every USB transaction with its bus time to FILE\n"
        "      --usb-addr N        USB address the device gets (default 1)\n"
        "\n"
        "Samples\n"
        "      --rx SPEC           RX sample source of all channels (default tone)\n"
        "      --rx-b SPEC         RX sample source of channel B, if it differs\n"
        "                            tone[:freq=<cycles/sample>,ampl=<0..1>,phase=<turns>]\n"
        "                            file:<path>  or  file:path=<path>,fmt=ci16|ci8|cf32\n"
        "                                         (played in a loop)\n"
        "                            ramp[:step=<n>]\n"
        "                            zero\n"
        "      --tx-dump FILE      write the TX samples of channel A to FILE (ci16)\n"
        "      --rx-clk HZ         fixed clock of the RX sample port (default: what the\n"
        "                          host programs into the clock generator model)\n"
        "      --tx-clk HZ         fixed clock of the TX sample port\n"
        "\n"
        "Devices\n"
        "      --i2c BUS:ADDR=MODEL[,OPT...]   put a device model on an I2C bus\n"
        "      --spi BUS=MODEL[,OPT...]        replace the device of an SPI bus\n"
        "      --uart BUS=MODEL[,OPT...]       connect a device to a UART\n"
        "      --rffe BUS:USID=MODEL[,OPT...]  put a device model on an RFFE bus\n"
        "                          MODEL none removes the device\n"
        "      --list-devices      list the device models and exit\n"
        "\n"
        "Debug\n"
        "      --wave FILE         dump all signals of the gateware to FILE (FST);\n"
        "                          needs a build with -DVSIM_TRACE=ON, large and slow\n"
        "      --wave-from MS      start the dump at this simulation time\n"
        "      --wave-len MS       stop the dump after this much simulation time\n"
        "  -v, --verbose           more log output (-vv: every bus transaction)\n"
        "  -q, --quiet             errors and warnings only\n"
        "  -h, --help\n"
        "\n"
        "Buses of this board and their default devices:\n%s",
        prog, board->name(), board->describe_buses().c_str());
}

int main(int argc, char** argv)
{
    enum {
        OPT_ONCE = 256, OPT_NO_IOMMU, OPT_MAX_PAYLOAD, OPT_MAX_READ_REQ, OPT_CPL_DELAY, OPT_TX_STALL, OPT_HOST_GAP, OPT_IRQ_LATENCY,
        OPT_USB, OPT_USB_FULL_SPEED, OPT_USB_TOKEN_LOSS, OPT_USB_BAD_CRC, OPT_USB_SEED, OPT_USB_DUMP, OPT_USB_ADDR,
        OPT_RX, OPT_RX_B, OPT_TX_DUMP, OPT_RX_CLK, OPT_TX_CLK, OPT_I2C, OPT_SPI, OPT_UART, OPT_RFFE, OPT_LIST, OPT_WAVE, OPT_WAVE_FROM, OPT_WAVE_LEN,
    };
    static const struct option longopts[] = {
        { "socket",       required_argument, nullptr, 's' },
        { "tlp-dump",     required_argument, nullptr, 't' },
        { "once",         no_argument,       nullptr, OPT_ONCE },
        { "no-iommu",     no_argument,       nullptr, OPT_NO_IOMMU },
        { "max-payload",  required_argument, nullptr, OPT_MAX_PAYLOAD },
        { "max-read-req", required_argument, nullptr, OPT_MAX_READ_REQ },
        { "cpl-delay",    required_argument, nullptr, OPT_CPL_DELAY },
        { "tx-stall",     required_argument, nullptr, OPT_TX_STALL },
        { "host-gap",     required_argument, nullptr, OPT_HOST_GAP },
        { "irq-latency",  required_argument, nullptr, OPT_IRQ_LATENCY },
        { "usb",          optional_argument, nullptr, OPT_USB },
        { "usb-full-speed", no_argument,     nullptr, OPT_USB_FULL_SPEED },
        { "usb-token-loss", required_argument, nullptr, OPT_USB_TOKEN_LOSS },
        { "usb-bad-crc",  required_argument, nullptr, OPT_USB_BAD_CRC },
        { "usb-seed",     required_argument, nullptr, OPT_USB_SEED },
        { "usb-dump",     required_argument, nullptr, OPT_USB_DUMP },
        { "usb-addr",     required_argument, nullptr, OPT_USB_ADDR },
        { "rx",           required_argument, nullptr, OPT_RX },
        { "rx-b",         required_argument, nullptr, OPT_RX_B },
        { "tx-dump",      required_argument, nullptr, OPT_TX_DUMP },
        { "rx-clk",       required_argument, nullptr, OPT_RX_CLK },
        { "tx-clk",       required_argument, nullptr, OPT_TX_CLK },
        { "i2c",          required_argument, nullptr, OPT_I2C },
        { "spi",          required_argument, nullptr, OPT_SPI },
        { "uart",         required_argument, nullptr, OPT_UART },
        { "rffe",         required_argument, nullptr, OPT_RFFE },
        { "list-devices", no_argument,       nullptr, OPT_LIST },
        { "wave",         required_argument, nullptr, OPT_WAVE },
        { "wave-from",    required_argument, nullptr, OPT_WAVE_FROM },
        { "wave-len",     required_argument, nullptr, OPT_WAVE_LEN },
        { "verbose",      no_argument,       nullptr, 'v' },
        { "quiet",        no_argument,       nullptr, 'q' },
        { "help",         no_argument,       nullptr, 'h' },
        { nullptr, 0, nullptr, 0 },
    };

    ServerOptions opt;
    UsbipOptions uopt;
    bool help = false;
    int c;

    opt.board.rx_spec[0] = "tone";

    while ((c = getopt_long(argc, argv, "s:t:vqh", longopts, nullptr)) != -1) {
        switch (c) {
        case 's': opt.socket_path = optarg; break;
        case 't': opt.tlp_dump = optarg; break;
        case OPT_ONCE: opt.once = true; break;
        case OPT_NO_IOMMU: opt.iommu = false; break;
        case OPT_MAX_PAYLOAD: opt.board.pcie.max_payload = (unsigned)strtoul(optarg, nullptr, 0); break;
        case OPT_MAX_READ_REQ: opt.board.pcie.max_read_req = (unsigned)strtoul(optarg, nullptr, 0); break;
        case OPT_CPL_DELAY: opt.board.pcie.cpl_delay = (unsigned)strtoul(optarg, nullptr, 0); break;
        case OPT_TX_STALL: opt.board.pcie.tx_stall_permille = (unsigned)strtoul(optarg, nullptr, 0); break;
        case OPT_HOST_GAP: opt.board.pcie.host_gap = (unsigned)strtoul(optarg, nullptr, 0); break;
        case OPT_IRQ_LATENCY: opt.board.pcie.irq_latency = (unsigned)strtoul(optarg, nullptr, 0); break;
        case OPT_USB:
            opt.board.usb = true;
            if (optarg)
                uopt.port = (unsigned)strtoul(optarg, nullptr, 0);
            break;
        case OPT_USB_FULL_SPEED: opt.board.usb_full_speed = true; break;
        case OPT_USB_TOKEN_LOSS: opt.board.usb_inject.token_loss = strtod(optarg, nullptr); break;
        case OPT_USB_BAD_CRC: opt.board.usb_inject.bad_crc = strtod(optarg, nullptr); break;
        case OPT_USB_SEED: opt.board.usb_inject.seed = (uint32_t)strtoul(optarg, nullptr, 0); break;
        case OPT_USB_DUMP: opt.board.usb_dump = optarg; break;
        case OPT_USB_ADDR: uopt.dev_addr = (unsigned)strtoul(optarg, nullptr, 0) & 0x7f; break;
        case OPT_RX: opt.board.rx_spec[0] = optarg; break;
        case OPT_RX_B: opt.board.rx_spec[1] = optarg; break;
        case OPT_TX_DUMP: opt.board.tx_dump = optarg; break;
        case OPT_RX_CLK: opt.board.rx_clk_hz = strtod(optarg, nullptr); break;
        case OPT_TX_CLK: opt.board.tx_clk_hz = strtod(optarg, nullptr); break;
        case OPT_I2C: opt.board.i2c.push_back(optarg); break;
        case OPT_SPI: opt.board.spi.push_back(optarg); break;
        case OPT_UART: opt.board.uart.push_back(optarg); break;
        case OPT_RFFE: opt.board.rffe.push_back(optarg); break;
        case OPT_WAVE: opt.board.wave = optarg; break;
        case OPT_WAVE_FROM: opt.board.wave_from_ms = strtod(optarg, nullptr); break;
        case OPT_WAVE_LEN: opt.board.wave_len_ms = strtod(optarg, nullptr); break;
        case OPT_LIST:
            list_models<I2cDevice>("I2C device models:");
            list_models<SpiDevice>("SPI device models:");
            list_models<UartDevice>("UART device models:");
            list_models<RffeDevice>("RFFE device models:");
            return 0;
        case 'v': g_log_level++; break;
        case 'q': g_log_level = LOG_WARN; break;
        case 'h': help = true; break;
        default:
            fprintf(stderr, "Try %s --help\n", argv[0]);
            return 2;
        }
    }
    if (optind < argc) {
        fprintf(stderr, "%s: unexpected argument `%s'\n", argv[0], argv[optind]);
        return 2;
    }
    if (opt.board.rx_spec[1].empty())
        opt.board.rx_spec[1] = opt.board.rx_spec[0];
    if (opt.board.pcie.tx_stall_permille > 999)
        opt.board.pcie.tx_stall_permille = 999;

    Verilated::commandArgs(argc, argv);

    if (help) {
        // The bus list comes from a board instance
        HostMemory mem;
        std::string error;
        std::unique_ptr<Board> board(create_board());
        int level = g_log_level;
        g_log_level = LOG_ERROR;
        board->init(opt.board, &mem, nullptr, &error);
        g_log_level = level;
        usage(argv[0], board.get());
        return 0;
    }

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_signal;
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);
    signal(SIGPIPE, SIG_IGN);

    // Check the options on a board before any client connects
    {
        HostMemory mem;
        std::string error;
        std::unique_ptr<Board> board(create_board());
        int level = g_log_level;
        g_log_level = LOG_WARN;
        bool ok = board->init(opt.board, &mem, nullptr, &error);
        g_log_level = level;
        if (!ok) {
            fprintf(stderr, "%s: %s\n", argv[0], error.c_str());
            return 2;
        }
    }

    const UsbInject& inj = opt.board.usb_inject;
    if ((opt.board.usb_full_speed || inj.token_loss != 0 || inj.bad_crc != 0) && !opt.board.usb) {
        fprintf(stderr, "%s: --usb-full-speed, --usb-token-loss and --usb-bad-crc need the USB mode (--usb)\n", argv[0]);
        return 2;
    }
    if (inj.token_loss < 0 || inj.token_loss > 1 || inj.bad_crc < 0 || inj.bad_crc > 1) {
        fprintf(stderr, "%s: --usb-token-loss and --usb-bad-crc take a probability from 0 to 1\n", argv[0]);
        return 2;
    }

    if (opt.board.usb) {
        uopt.once = opt.once;
        uopt.board = opt.board;
        UsbipServer usb(uopt);
        if (usb.open())
            return 1;
        return usb.run() ? 1 : 0;
    }

    Server server(opt);
    if (server.open())
        return 1;

    return server.run() ? 1 : 0;
}
